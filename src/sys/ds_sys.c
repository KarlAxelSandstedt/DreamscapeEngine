/* before every include: keeps winsock.h out of windows.h (winsock2.h in win_socket.c) */
#define WIN32_LEAN_AND_MEAN

#include "sys_filesystem.c"
#include "sys_event.c"
#include "sys_init.c"
#include "sys_input.c"

#if __DS_PLATFORM__ == __DS_LINUX__

#include "linux/linux_filesystem.c"
#include "linux/linux_random.c"
#include "linux/linux_socket.c"

#elif __DS_PLATFORM__ == __DS_WIN64__

#include "windows/win_filesystem.c"
#include "windows/win_random.c"
#include "windows/win_socket.c"

#else
#error
#endif
