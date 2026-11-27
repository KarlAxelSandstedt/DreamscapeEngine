/*
==========================================================================
    Copyright (C) 2026 Axel Sandstedt 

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


struct slot ds_SensorLookup(const struct ds_Dynamics *pipeline, const ds_ShapeId sensor)
{
    struct slot slot = { .address = NULL, .index = U32_MAX };
    const struct ds_Shape *shape = ds_ShapeLookup(pipeline, sensor).address;
    if (shape && ds_ShapeSensorCheck(shape))
    {
        slot.address = pipeline->sensor_pool.buf + shape->sensor;
        slot.index = shape->sensor;
    }

    return slot;
}

ds_Array(ds_SensorData) ds_SensorFetchBodyData(struct arena *mem, const struct ds_Dynamics *pipeline, const ds_ShapeId sensor, const u64 ns)
{
    return (ds_Array(ds_SensorData)) { .buf = NULL, .length = 0, .base = U32_MAX };
}

ds_Array(ds_SensorData) ds_SensorFetchShapeData(struct arena *mem, const struct ds_Dynamics *pipeline, const ds_ShapeId sensor, const u64 ns)
{
    return (ds_Array(ds_SensorData)) { .buf = NULL, .length = 0, .base = U32_MAX };
}
