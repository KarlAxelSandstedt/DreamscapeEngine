/*
==========================================================================
    Copyright (C) 2025, 2026 Axel Sandstedt 

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
==========================================================================
*/

#include <stdlib.h>

#include "ds_random.h"
#include "ds_job.h"


struct ds_JobScheduler *g_scheduler = NULL;

/*
Internals
=========
Work-stealing deque: when the owner grows a deque, the old block is not freed. That greatly simplifies the
synchronization with stealers, which may still read the old block, and costs little: the size doubles each time,
so the old blocks add up to at most the current one (2^0 + 2^1 + ... + 2^(n-1) = 2^n - 1 <= 2^n). Ideally the
initial size is tuned so that no growth happens; ds_WSDequeDealloc frees every block.

Phases: sharing growable job arrays between threads is nasty business, so each phase allocates the maximum number
of jobs of every type up front, at the cost of reserving more memory than used.

Parallel-for chains end in a dummy loop so that "loop i finished" always has a loop i + 1 to release:
    (1) thread T1 reaches loop i + 1 and spins acquiring loop[i + 1].a_ready,
    (2) thread T2 works in loop i,
    (3) T2 finishes loop i and releases loop[i + 1].a_ready.
The last loop releases the dummy, which ds_ParallelForChainWait waits on.

Open questions on PFWait (owner's notes, moved from ds_job.h):
    2. Can we simplify the exponential pause stuff, or is it fine to only use << 1 increments?

    3. We need to make sched_yield platform idependent,

         PLATFORMS REQUIRED:

                 Windows
                 Linux

         POSSIBLE FUTURE PLATFORMS

                 modern game consoles
*/


static void ds_WSDequeStaticAssert(void)
{
    ds_StaticAssert((u64) &((struct ds_WSDeque *)0)->a_top == 0, "");
    ds_StaticAssert((u64) &((struct ds_WSDeque *)0)->a_bottom == 64, "");
    ds_StaticAssert((u64) &((struct ds_WSDeque *)0)->a_mem_count == 128, "");
    ds_StaticAssert((u64) &((struct ds_WSDeque *)0)->owner == 132, "");
    ds_StaticAssert((u64) &((struct ds_WSDeque *)0)->to_publish == 136, "");
    ds_StaticAssert(sizeof(struct ds_WSDeque) == 15*DS_CACHE_LINE, "Unexpected size of ds_WSDeque");
}

static void ds_WorkerStaticAssert(void)
{
    ds_StaticAssert((u64) &((struct ds_Worker *)0)->thr == 0, "");
    ds_StaticAssert(sizeof(struct ds_Worker) == DS_CACHE_LINE, "Unexpected size of ds_Worker");
}

static void ds_JobSchedulerStaticAssert(void)
{
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->worker == 0, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->deque < DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->seed_deque < DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->global_deque < DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->phase < DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->worker_count < DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->a_running < DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->steal_attempts < DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->jobs_are_available == DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->a_workers_waiting == 2*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->a_seeds_remaining == 3*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->phase_completed == 4*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_JobScheduler *)0)->global_job == 5*DS_CACHE_LINE, "");
    ds_StaticAssert(sizeof(struct ds_JobScheduler) == 6*DS_CACHE_LINE, "Unexpected size of ds_JobScheduler");
}

static void ds_ParallelForStaticAssert(void)
{
    ds_StaticAssert((u64) &((struct ds_ParallelFor *)0)->a_ready == 0*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_ParallelFor *)0)->a_next == 1*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_ParallelFor *)0)->a_completed == 2*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_ParallelFor *)0)->index_count >= 3*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_ParallelFor *)0)->range_count >= 3*DS_CACHE_LINE, "");
    ds_StaticAssert((u64) &((struct ds_ParallelFor *)0)->range_index_count_max >= 3*DS_CACHE_LINE, "");
    ds_StaticAssert(sizeof(struct ds_ParallelFor) == 4*DS_CACHE_LINE, "Unexpected size of ds_ParallelFor");
}

static void ds_JobPhaseStaticAssert(void)
{
    ds_StaticAssert((u64) &((struct ds_JobPhase *)0)->a_jobs_remaining == 64, "");
    ds_StaticAssert(sizeof(struct ds_JobPhase) == 2*DS_CACHE_LINE, "Unexpected size of ds_JobPhase");
}

static void ds_PaddedCounterStaticAssert(void)
{
    ds_StaticAssert((u64) &((struct ds_PaddedCounter *)0)->a_counter == 0, "");
    ds_StaticAssert(sizeof(struct ds_PaddedCounter) == DS_CACHE_LINE, "Unexpected size of ds_PaddedCounter");
}

void ds_WSDequeAlloc(struct ds_WSDeque *deque, const u32 owner, const u64 len)
{
    ds_Assert(len);

    deque->owner = owner;
    deque->to_publish = 0;
    deque->mem[0].len = PowerOfTwoCeil(len);
    deque->mem[0].mask = deque->mem[0].len - 1;
    deque->mem[0].id = ds_Alloc(deque->mem[0].len*sizeof(ds_JobId), DS_CACHE_LINE);
    if (!deque->mem[0].id) 
	{
		LogString(T_SYSTEM, S_FATAL, "Failed to allocate the deque, exiting.");
		FatalCleanupAndExit();
	}

    /* We begin counting from 1 and not 0 in order to prevent an underflow bug in the original paper within PopBottom. */
    AtomicStoreRlx64(&deque->a_bottom, 1);
    AtomicStoreRel32(&deque->a_mem_count, 1);
    AtomicStoreRel64(&deque->a_top, 1);
}

static void ds_WSDequeRealloc(struct ds_WSDeque *deque)
{
    const u32 local_mem_count = AtomicLoadRlx32(&deque->a_mem_count);
    ds_Assert(local_mem_count < 32);
    ds_Assert(deque->mem[local_mem_count-1].len < (u64) 1 << 63);

    deque->mem[local_mem_count].len = 2*deque->mem[local_mem_count - 1].len;
    deque->mem[local_mem_count].mask = deque->mem[local_mem_count].len - 1;
    deque->mem[local_mem_count].id = ds_Alloc(deque->mem[local_mem_count].len*sizeof(ds_JobId), DS_CACHE_LINE);
    if (!deque->mem[local_mem_count].id)
    {
		LogString(T_SYSTEM, S_FATAL, "Failed to reallocate memSlot in ds_Realloc, exiting.");
		FatalCleanupAndExit();
    }

    const u64 local_bottom = AtomicLoadRlx64(&deque->a_bottom);
    const u64 local_top = AtomicLoadRlx64(&deque->a_top);
    const u64 new_mask = deque->mem[local_mem_count].mask;
    const u64 old_mask = deque->mem[local_mem_count - 1].mask;
    for (u64 i = local_top; i < local_bottom + deque->to_publish; ++i)
    {
        AtomicStoreRlx32(&deque->mem[local_mem_count].id[i & new_mask]
                        , deque->mem[local_mem_count - 1].id[i & old_mask]);
    }

    AtomicStoreRel32(&deque->a_mem_count, local_mem_count+1);
}

void ds_WSDequeDealloc(struct ds_WSDeque *deque)
{
    const u32 local_mem_count = AtomicLoadAcq32(&deque->a_mem_count);
    if (1 < local_mem_count)
    {
        Log(T_SYSTEM, S_WARNING, "ds_WSDeque has been reallocated, largest size used: %lu. Since memory is not reclaimed, consider tuning the initial size.", deque->mem[local_mem_count-1].len);
    }

    for (u32 i = 0; i < local_mem_count; ++i)
    {
        ds_Free(deque->mem[i].id);
    }
}

void ds_WSDequePushBottom(struct ds_WSDeque *deque, const ds_JobId id)
{
    ds_Assert(deque->owner == ds_ThreadSelfIndex());

    u32 local_mem_count = AtomicLoadRlx32(&deque->a_mem_count);
    const u64 local_bottom = AtomicLoadRlx64(&deque->a_bottom);
    /*
     * acquire (Le et al.): a stealer reads slot t, then CASes a_top to t + 1 (seq_cst). Seeing that a_top here
     * orders its read of the slot before the owner's later write of a new id into the same physical slot
     * (index t + len); relaxed, a weakly ordered core may let the stealer read the new id and still succeed.
     */
    const u64 local_top = AtomicLoadAcq64(&deque->a_top);
    if (deque->to_publish + local_bottom - local_top >= deque->mem[local_mem_count-1].len)
    {
        ds_WSDequeRealloc(deque);
        local_mem_count = AtomicLoadRlx32(&deque->a_mem_count);
    }

    const u32 index = (u32) ((deque->to_publish + local_bottom) & deque->mem[local_mem_count-1].mask);
    deque->to_publish += 1;
    AtomicStoreRlx32(&deque->mem[local_mem_count-1].id[index], id);
}

void ds_WSDequePublish(struct ds_WSDeque *deque)
{
    const u64 local_bottom = AtomicLoadRlx64(&deque->a_bottom);
    AtomicStoreRel64(&deque->a_bottom, local_bottom + deque->to_publish);
    deque->to_publish = 0;
}

ds_JobId ds_WSDequeTryPopBottom(struct ds_WSDeque *deque)
{
    ds_Assert(deque->owner == ds_ThreadSelfIndex());
    ds_Assert(deque->to_publish == 0);

    const u64 local_bottom_t0 = AtomicLoadRlx64(&deque->a_bottom) - 1;
    const u32 local_mem_count = AtomicLoadRlx32(&deque->a_mem_count);

    /*
     * In order to get a correct lower-bound of elements in the snapshot at time t0, we must enforce
     * the instruction (and memory) order
     *              (1) store: a_bottom = local_bottom_t0 
     *              (2)  load: local_top_t1 = a_top;
     *
     * The lower-bound of elements in the deque at t0 then becomes
     *
     *      local_bottom_t0 - local_top_t0 >= local_bottom_t0 - local_top_t1, 
     *
     * which enables the safe CAS-less pop for the common case of a filled Deque.
     * The fence orders the store of a_bottom before the load of a_top; with the stealer's fence (PopTop) the
     * two sides cannot both miss each other's write (a store-load pair needs seq_cst, Le et al.).
     */
    AtomicStoreRlx64(&deque->a_bottom, local_bottom_t0);
    ds_MemoryFenceSeqCst;
    u64 local_top_t1 = AtomicLoadRlx64(&deque->a_top);

    ds_JobId id = DS_JOB_ID_EMPTY;
    if (local_top_t1 <= local_bottom_t0)
    {
        const struct ds_WSDequeMem *mem = deque->mem + local_mem_count - 1;
        id = AtomicLoadRlx32(&mem->id[local_bottom_t0 & mem->mask]);
        if (local_top_t1 == local_bottom_t0)
        {
            /* We contend with stealers for the last element */
            /* seq_cst: with the fences, the CASes on a_top form one total order, so a pop and a steal never both take the last id */
            if (!AtomicCompareExchangeSeqCstRlx64(&deque->a_top, &local_top_t1, local_top_t1+1))
            {
                id = DS_JOB_ID_NULL;
            }
            AtomicStoreRlx64(&deque->a_bottom, local_bottom_t0 + 1);
        }
    }
    else
    {
        AtomicStoreRlx64(&deque->a_bottom, local_bottom_t0 + 1);
    }

    return id;
}

ds_JobId ds_WSDequeTrySteal(struct ds_WSDeque *deque)
{
    u32 id = DS_JOB_ID_EMPTY;
    u64 local_top = AtomicLoadRlx64(&deque->a_top);
    /*
     * The fence orders the load of a_top before the load of a_bottom against the owner's store-fence-load in
     * PopBottom: one of the two sides sees the other's write (Le et al.).
     */
    ds_MemoryFenceSeqCst;
    const u64 local_bottom = AtomicLoadAcq64(&deque->a_bottom);
    if (local_top < local_bottom)
    {
        /* 
         * At this point, owner may have allocated new memory so our acquisition of a_bottom 
         * may not be enough, thus we require a Aquire load here. 
         */
        const u32 local_mem_count = AtomicLoadAcq32(&deque->a_mem_count);
        const struct ds_WSDequeMem *mem = deque->mem + local_mem_count - 1;
        id = AtomicLoadRlx32(&mem->id[local_top & mem->mask]);
        /* seq_cst: the CASes on a_top form one total order with the owner's (PopBottom) */
        if (!AtomicCompareExchangeSeqCstRlx64(&deque->a_top, &local_top, local_top+1))
        {
            id = DS_JOB_ID_NULL;
        }
    }

    return id;
}

static void ds_WorkerRunJob(const ds_JobId job)
{
    struct ds_WSDeque *deque = g_scheduler->deque + ds_ThreadSelfIndex();
    const u32 job_diff = g_scheduler->phase->dispatch(job);

    /* TODO: If this is costly, maybe we can skip this while running tasks in own deque, and do 
     * a batch update before/after stealing. Trade-off becomes early publishing vs. less updates a_remaining
     */
    const u32 local_remaining = ds_JobPhaseAddFetchRemaining(g_scheduler->phase, job_diff);
    if (deque->to_publish)
    {
        ds_WSDequePublish(deque);
    }

    if (local_remaining == 0)
    {
        SemaphorePost(&g_scheduler->phase_completed);
    }
}

static void ds_TrySeedAndRunJobs(struct ds_Worker *w, const u32 thread)
{
    /* When we get here, we know for sure that the deque we own is empty. We check if there are any special
     * seed tasks to grab, and seed of deque if that is the case. */

    //TODO(Simplification): Instead of using a separate Deque, we could just use a atomic counter, since all
    //seeds are assumed to be published immediately?
    //const u32 local_seed_next = AtomicFetchAddRlx32(&a_seeds_next);
    //if (local_seed_next < a_seeds_count)
    //{
    //    ds_WorkerRunJob(g_scheduler->phase->seed_job[local_seed_next]);
    //}
    
    /* (1) Seed and run as many jobs in owned Deque as possible */
    u32 job;
    u32 local_seeds_remaining = AtomicLoadRlx32(&g_scheduler->a_seeds_remaining);
    while (local_seeds_remaining)
    {
        if (AtomicCompareExchangeRlxRlx32(&g_scheduler->a_seeds_remaining, &local_seeds_remaining, local_seeds_remaining - 1))
        {
            while ((job = ds_WSDequeTrySteal(g_scheduler->seed_deque)) == DS_JOB_ID_NULL || job == DS_JOB_ID_EMPTY);
            ds_WorkerRunJob(job);

            while ((job = ds_WSDequeTryPopBottom(g_scheduler->deque + thread)) != DS_JOB_ID_EMPTY)
            {
                if (job != DS_JOB_ID_NULL)
                {
                    ds_WorkerRunJob(job);
                }
            }
        }
    }

    /* No more seed tasks, try to steal. If we succeed in stealing a task, we check our own deque again for work. */
RUN_JOBS:
    while ((job = ds_WSDequeTryPopBottom(g_scheduler->deque + thread)) != DS_JOB_ID_EMPTY)
    {
        if (job != DS_JOB_ID_NULL)
        {
            ds_WorkerRunJob(job);
        }
    }

    for (u32 i = 0; i < g_scheduler->steal_attempts; ++i)
    {
        const u32 index = (u32) RngU64Range(0, g_scheduler->worker_count-1);
        if (index != thread && (job = ds_WSDequeTrySteal(g_scheduler->deque + index)) != DS_JOB_ID_NULL && job != DS_JOB_ID_EMPTY)
        {
            ds_WorkerRunJob(job);
            goto RUN_JOBS;
        }
    }
}

static void ds_WorkerRunGlobalJobs(void)
{
    ds_JobId index;
    while ((index = ds_WSDequeTrySteal(g_scheduler->global_deque)) != DS_JOB_ID_EMPTY)
    {
        if (index != DS_JOB_ID_NULL)
        {
            struct ds_GlobalJob *global_job = g_scheduler->global_job.buf + index;
            ProfZoneNamed("GlobalJob");
            {
                global_job->job(global_job->args);
            }
            ProfZoneEnd;
            AtomicStoreRel32(&global_job->a_finished, 1);
        }
    }
}

void ds_WorkerMain(ds_Thread *thr)
{
	struct ds_Worker *w = ds_ThreadArguments(thr);
	ds_AssertString(w == g_scheduler->worker + ds_ThreadSelfIndex(), "worker slot i belongs to thread index i");

	ThreadXoshiro256InitSequence(ds_ThreadSelfIndex());
#ifdef DS_PERFORMANCE_MEASUREMENT_API
	PerfCyclesThreadInit();
#endif

	while (AtomicLoadAcq32(&g_scheduler->a_running) == 0);

	w->thr = thr;
	AtomicFetchAddSeqCst32(&g_scheduler->a_running, 1);
	LogString(T_SYSTEM, S_NOTE, "ds_Worker setup finished");

    const u32 index_self = ds_ThreadSelfIndex();
	while (AtomicLoadRlx32(&g_scheduler->a_running))
	{
		/* No more work, we go to sleep and wait until we aquire new work.
         *
         * TODO:
         * Optimization: If sempahore turns out to be to much overhead explore 
         *      - futexes (Linux)
         *      - WaitOnAddress + WakeByAddressSingle (Windows)
		 */
        AtomicFetchAddRlx32(&g_scheduler->a_workers_waiting, 1);
		SemaphoreWait(&g_scheduler->jobs_are_available);
        AtomicFetchSubRlx32(&g_scheduler->a_workers_waiting, 1);

        ds_WorkerRunGlobalJobs();
        ds_TrySeedAndRunJobs(g_scheduler->worker + index_self, index_self);
	}

#ifdef DS_PERFORMANCE_MEASUREMENT_API
	PerfCyclesThreadShutdown();
#endif
}

void ds_MasterRunAvailableJobs(void)
{
    ds_Assert(ds_ThreadSelfIndex() == 0);

    ds_TrySeedAndRunJobs(g_scheduler->worker + 0, 0);
}

u32 ds_MasterGlobalJobPush(void (*job)(void *), void *args)
{
    ds_Assert(ds_ThreadSelfIndex() == 0);

    const struct slot slot = ds_PoolAdd(g_scheduler->global_job);
    if (slot.index == POOL_NULL)
    {
        LogString(T_SYSTEM, S_FATAL, "The global job pool is full, exiting.");
        FatalCleanupAndExit();
    }

    struct ds_GlobalJob *global_job = slot.address;
    global_job->job = job;
    global_job->args = args;
    AtomicStoreRlx32(&global_job->a_finished, 0);

    /* the publish releases the slot's fields to whoever takes its index */
    ds_WSDequePushBottom(g_scheduler->global_deque, slot.index);
    ds_WSDequePublish(g_scheduler->global_deque);
    SemaphorePost(&g_scheduler->jobs_are_available);

    return slot.index;
}

void *ds_MasterGlobalJobWaitAndDealloc(const u32 index)
{
    ds_Assert(ds_ThreadSelfIndex() == 0);
    ds_Assert(index != U32_MAX);

    ds_Assert(index < g_scheduler->global_job.count_max);
    ds_Assert(ds_PoolSlotAllocated(g_scheduler->global_job.buf + index));

    const struct ds_GlobalJob *awaited = g_scheduler->global_job.buf + index;
    while (!AtomicLoadAcq32(&awaited->a_finished))
    {
        const ds_JobId queued = ds_WSDequeTryPopBottom(g_scheduler->global_deque);
        if (queued == DS_JOB_ID_EMPTY || queued == DS_JOB_ID_NULL)
        {
            break;
        }

        struct ds_GlobalJob *global_job = g_scheduler->global_job.buf + queued;
        ProfZoneNamed("GlobalJob");
        {
            global_job->job(global_job->args);
        }
        ProfZoneEnd;
        AtomicStoreRel32(&global_job->a_finished, 1);
    }

    /* only the master pushes: the deque stays empty, the job is running on a worker */
    while (!AtomicLoadAcq32(&awaited->a_finished))
    {
        ds_CpuPause(8);
    }

    void *args = awaited->args;
    ds_PoolRemove(g_scheduler->global_job, index);

    return args;
}

void ds_JobSchedulerInit(struct arena *mem_persistent, const u32 thread_count, const u64 stacksize, const u64 scratchsize, const u32 scratch_count, const u64 initial_deque_size, const u32 global_job_max_count)
{
	Log(T_SYSTEM, S_NOTE, "ds_JobScheduler worker count: %u", thread_count);

    /* zeroed: workers read a_running as soon as they start */
    g_scheduler = ArenaPushAlignedZero(mem_persistent, sizeof(struct ds_JobScheduler), DS_CACHE_LINE);
    g_scheduler->worker_count = thread_count;
	g_scheduler->worker = ArenaPushAlignedZero(mem_persistent, thread_count*sizeof(struct ds_Worker), DS_CACHE_LINE);	
    g_scheduler->deque = ArenaPushAligned(mem_persistent, thread_count*sizeof(struct ds_WSDeque), DS_CACHE_LINE);
    g_scheduler->seed_deque = ArenaPushAligned(mem_persistent, sizeof(struct ds_WSDeque), DS_CACHE_LINE);
    g_scheduler->global_deque = ArenaPushAligned(mem_persistent, sizeof(struct ds_WSDeque), DS_CACHE_LINE);
    g_scheduler->phase = NULL;
    g_scheduler->steal_attempts = (4*thread_count < 64)
                                    ? 4*thread_count
                                    : 64;

    //AtomicStoreRlx32(&g_scheduler->parallel_for.a_running);
    //AtomicStoreRlx32(&g_scheduler->a_state, PARALLEL_FOR_COMPLETED);
	SemaphoreInit(&g_scheduler->jobs_are_available, 0);
    SemaphoreInit(&g_scheduler->phase_completed, 0);
    ds_WSDequeAlloc(g_scheduler->seed_deque, 0, initial_deque_size);
    ds_WSDequeAlloc(g_scheduler->global_deque, 0, global_job_max_count);
    ds_PoolAlloc(mem_persistent, g_scheduler->global_job, global_job_max_count, NOT_GROWABLE);
	for (u32 i = 0; i < thread_count; ++i)
	{
        ds_WSDequeAlloc(g_scheduler->deque + i, i, initial_deque_size);
	}

    AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, 0);
    AtomicStoreRlx32(&g_scheduler->a_workers_waiting, 0);
    AtomicStoreRlx32(&g_scheduler->a_running, 0);

	/* NOTE: worker 0: reserved for main thread */
    g_scheduler->worker[0].thr = g_tl_self;
	for (u32 i = 1; i < thread_count; ++i)
	{
		/* indices are assigned in clone order, so clone i is thread index i */
		const ds_Thread *thr = ds_ThreadClone(mem_persistent, ds_WorkerMain, g_scheduler->worker + i, stacksize, scratchsize, scratch_count);
		ds_AssertString(ds_ThreadIndex(thr) == i, "no other ds_ThreadClone before the scheduler's workers");
	}

    /*
     * Start handshake: a_running 0 -> 1 releases the workers; each sets its thr and increments it, so
     * a_running == worker_count once every worker has registered.
     */
	AtomicFetchAddRel32(&g_scheduler->a_running, 1);

	while ((u32) AtomicLoadSeqCst32(&g_scheduler->a_running) < g_scheduler->worker_count);
}

void ds_JobSchedulerShutdown(void)
{
    AtomicStoreRlx32(&g_scheduler->a_running, 0);
	for (u32 i = 1; i < g_scheduler->worker_count; ++i)
	{
        SemaphorePost(&g_scheduler->jobs_are_available);
	}

	for (u32 i = 1; i < g_scheduler->worker_count; ++i)
	{
		ds_ThreadWait(g_scheduler->worker[i].thr);
	}

	for (u32 i = 0; i < g_scheduler->worker_count; ++i)
	{
	    ds_WSDequeDealloc(g_scheduler->deque + i);
	}
	ds_WSDequeDealloc(g_scheduler->seed_deque);
	ds_WSDequeDealloc(g_scheduler->global_deque);
	ds_PoolDealloc(g_scheduler->global_job);

	SemaphoreDestroy(&g_scheduler->jobs_are_available);
    SemaphoreDestroy(&g_scheduler->phase_completed);
}

void ds_JobPhaseAlloc(struct arena *mem, struct ds_JobPhase *phase, const u32 job_type_count, ds_JobDispatchFunction dispatch)
{
    AtomicStoreRlx32(&phase->a_jobs_remaining, 0);
    phase->heap_allocated = (mem == NULL);
    phase->next = (mem)
        ? ArenaPushAligned(mem, job_type_count * sizeof(struct ds_PaddedCounter), DS_CACHE_LINE)
        : ds_Alloc(job_type_count * sizeof(struct ds_PaddedCounter), DS_CACHE_LINE);
    phase->next_len = job_type_count;
    phase->dispatch = dispatch;
}

void ds_JobPhaseDealloc(struct ds_JobPhase *phase)
{
    if (phase->heap_allocated)
    {
        ds_Free(phase->next);
        phase->next = NULL;
        phase->heap_allocated = 0;
    }
}

void ds_JobPhaseBegin(struct ds_JobPhase *phase)
{
    ds_Assert(0 == SemaphoreTryWait(&g_scheduler->phase_completed));
    ds_Assert(g_scheduler->phase == NULL);

    g_scheduler->phase = phase;
    ds_Assert(AtomicLoadRlx32(&phase->a_jobs_remaining) == 0);
    for (u32 i = 0; i < phase->next_len; ++i)
    {
        AtomicStoreRlx32(&phase->next[i].a_counter, 0); 
    }
}

void ds_JobPhaseEnd(void)
{
    SemaphoreWait(&g_scheduler->phase_completed);
    const u32 local_remaining = AtomicLoadAcq32(&g_scheduler->phase->a_jobs_remaining);
    ds_Assert(0 == SemaphoreTryWait(&g_scheduler->phase_completed));
    ds_Assert(0 == local_remaining);
    g_scheduler->phase = NULL;
}

u32 ds_JobPhaseAddFetchRemaining(struct ds_JobPhase *phase, const u32 new_jobs)
{
    return AtomicAddFetchRel32(&phase->a_jobs_remaining, new_jobs);
}

u32 ds_JobPhaseReserve(struct ds_JobPhase *phase, const u32 job_type, const u32 new_jobs_count)
{
    ds_Assert(job_type < phase->next_len);
    return AtomicFetchAddRlx32(&phase->next[job_type].a_counter, new_jobs_count);
}

struct ds_ParallelForChain ds_ParallelForChainAlloc(struct arena *frame, const u32 count)
{
    struct ds_ParallelForChain chain = { 0 };
    chain.count = count;
    chain.parallel_for = ArenaPushAligned(frame, (count+1)*sizeof(struct ds_ParallelFor), DS_CACHE_LINE);
    if (!chain.parallel_for)
    {
		LogString(T_SYSTEM, S_FATAL, "Failed to allocate ds_ParallelForChain, exiting.");
		FatalCleanupAndExit();
	}

    for (u32 i = 0; i < count + 1; ++i)
    {
        AtomicStoreRlx32(&chain.parallel_for[i].a_ready, 0);
        AtomicStoreRlx32(&chain.parallel_for[i].a_next, 0);
        AtomicStoreRlx32(&chain.parallel_for[i].a_completed, 0);
    }
    AtomicStoreRlx32(&chain.parallel_for[0].a_ready, 1);
    AtomicStoreRlx32(&chain.parallel_for[count].range_count, 0);
    return chain;        
}

void ds_ParallelForChainWait(struct ds_ParallelForChain *chain)
{
    const struct ds_ParallelFor *dummy = chain->parallel_for + chain->count;
    while (!AtomicLoadAcq32(&dummy->a_ready)) 
    {
        ds_CpuPause(1);
    }
}

void ds_ParallelForInit(struct ds_ParallelFor *pf, const u32 index_count, const u32 range_index_count_max)
{
    ds_Assert(range_index_count_max);

    pf->index_count = index_count;
    pf->range_count = (index_count + range_index_count_max - 1) / range_index_count_max;
    pf->range_index_count_max = range_index_count_max;
}

void ds_ParallelForRange(u32 *low, u32 *high, const struct ds_ParallelFor *pf, const u32 range_index)
{
    *low = range_index * pf->range_index_count_max;
    *high = (range_index+1 < pf->range_count)
                ? *low + pf->range_index_count_max
                : pf->index_count;
}
