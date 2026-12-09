/* Native World operations over the C ABI. Registration stays in _native.c. */
#define FSIM_PY_NO_BUFFER_TYPE
#include "_native_world.h"

#define SF(f, k) FSIM_PY_FIELD(fsim_vehicle_spec, f, k)
static const fsim_py_field spec_fields[] = {
    SF(name, FSIM_PY_STR), SF(type, FSIM_PY_STR), SF(latitude_deg, FSIM_PY_F64), SF(longitude_deg, FSIM_PY_F64),
    SF(altitude_msl_m, FSIM_PY_F64), SF(heading_deg, FSIM_PY_F64), SF(pitch_deg, FSIM_PY_F64), SF(roll_deg, FSIM_PY_F64),
    SF(airspeed_ms, FSIM_PY_F64), SF(on_ground, FSIM_PY_I32), SF(model, FSIM_PY_STR), SF(control_divider, FSIM_PY_U32),
    SF(fuel_fraction, FSIM_PY_F64)};
#undef SF
PyObject* world_step(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t steps = 1;
    if (!check_args(n, 0, 1, "step") || (n == 1 && !as_u32(args[0], &steps)) || !WORLD_IDLE(self)) return NULL;
    int rc;
    *self->busy = 1;
    Py_BEGIN_ALLOW_THREADS
    rc = fsim_world_step(self->world, steps);
    Py_END_ALLOW_THREADS
    *self->busy = 0;
    if (rc != FSIM_OK) return fail();
    Py_RETURN_NONE;
}
/* agent_audit() -> [(vehicle, controller, name, [(call, calls, refused), ...]), ...] (the referee's; AB-2d) */
PyObject* world_agent_audit(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    fsim_world* w = ((WorldObject*)o)->world;
    uint32_t count, i, k;
    PyObject* out;
    (void)args;
    if (!check_args(n, 0, 0, "agent_audit")) return NULL;
    count = fsim_world_agent_count(w);
    out = PyList_New(0);
    if (!out) return NULL;
    for (i = 0; i < count; ++i) {
        fsim_agent_audit a;
        fsim_audit_call* calls;
        PyObject *list, *row;
        fsim_agent_audit_init(&a);
        if (fsim_world_agent_audit(w, i, &a, NULL, 0) != FSIM_OK) {
            Py_DECREF(out);
            return fail();
        }
        calls = (fsim_audit_call*)PyMem_Malloc(sizeof(fsim_audit_call) * (a.call_count ? a.call_count : 1u));
        if (!calls) {
            Py_DECREF(out);
            return PyErr_NoMemory();
        }
        if (fsim_world_agent_audit(w, i, &a, calls, a.call_count) != FSIM_OK) {
            PyMem_Free(calls);
            Py_DECREF(out);
            return fail();
        }
        list = PyList_New(0);
        for (k = 0; list && k < a.call_count; ++k) {
            PyObject* t = Py_BuildValue("(sKK)", calls[k].call, (unsigned long long)calls[k].calls, (unsigned long long)calls[k].refused);
            if (!t || PyList_Append(list, t) < 0) {
                Py_XDECREF(t);
                Py_CLEAR(list);
                break;
            }
            Py_DECREF(t);
        }
        PyMem_Free(calls);
        if (!list) {
            Py_DECREF(out);
            return NULL;
        }
        row = Py_BuildValue("(IIsN)", a.vehicle, a.controller, a.name, list);
        if (!row || PyList_Append(out, row) < 0) {
            Py_XDECREF(row);
            Py_DECREF(out);
            return NULL;
        }
        Py_DECREF(row);
    }
    return out;
}

PyObject* world_agent_identity(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    (void)args;
    if (!check_args(n, 0, 0, "agent_identity")) return NULL;
    uint32_t vehicle = 0, controller = 0;
    const char* name = "";
    if (!fsim_agent_identity(((WorldObject*)o)->world, &vehicle, &controller, &name)) Py_RETURN_NONE;
    return Py_BuildValue("(IIs)", vehicle, controller, name);
}

PyObject* world_info(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    (void)args;
    if (!check_args(n, 0, 0, "info")) return NULL;
    return Py_BuildValue("{s:d,s:d,s:K,s:O,s:O,s:I}", "time", fsim_world_time(self->world), "step_seconds",
                         fsim_world_step_seconds(self->world), "vehicle_steps",
                         (unsigned long long)fsim_world_vehicle_steps(self->world), "published",
                         fsim_world_published(self->world) ? Py_True : Py_False, "recording",
                         fsim_world_recording(self->world) ? Py_True : Py_False, "vehicle_count",
                         fsim_world_vehicle_count(self->world));
}

PyObject* world_time(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    (void)args;
    if (!check_args(n, 0, 0, "time")) return NULL;
    return PyFloat_FromDouble(fsim_world_time(((WorldObject*)o)->world));
}
PyObject* world_create_vehicle(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    if (!check_args(n, 1, 1, "create_vehicle") || !WORLD_IDLE(self)) return NULL;
    fsim_vehicle_spec spec;
    fsim_vehicle_spec_init(&spec);
    if (fsim_py_set_fields(args[0], &spec, spec_fields, COUNT(spec_fields), "vehicle") < 0) return NULL;
    uint32_t id = 0;
    int rc;
    *self->busy = 1;
    Py_BEGIN_ALLOW_THREADS
    rc = fsim_world_create_vehicle(self->world, &spec, &id);
    Py_END_ALLOW_THREADS
    *self->busy = 0;
    if (rc != FSIM_OK) return fail();
    return PyLong_FromUnsignedLong(id);
}

PyObject* world_remove_vehicle(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id;
    if (!check_args(n, 1, 1, "remove_vehicle") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    if (fsim_world_remove_vehicle(self->world, id) != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

/* focus_viewer(id): the viewers follow the vehicle, once (ABI 1.47). */
PyObject* world_focus_viewer(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id;
    if (!check_args(n, 1, 1, "focus_viewer") || !as_u32(args[0], &id)) return NULL;
    if (fsim_world_focus_viewer(self->world, id) != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

/* set_destruction_mode_v1(mode): select VIS-M11 destruction & breakup mode. */
PyObject* world_set_destruction_mode_v1(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    int mode = 0;
    if (!check_args(n, 1, 1, "set_destruction_mode_v1") || !as_int(args[0], &mode) || !WORLD_IDLE(self)) return NULL;
    if (fsim_world_set_destruction_mode_v1(self->world, (int32_t)mode) != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

/* destruction_mode_v1() -> int */
PyObject* world_destruction_mode_v1(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    int32_t mode = 0;
    (void)args;
    if (!check_args(n, 0, 0, "destruction_mode_v1")) return NULL;
    if (fsim_world_destruction_mode_v1(self->world, &mode) != FSIM_OK) return fail();
    return PyLong_FromLong((long)mode);
}

/* reset_vehicle(id, spec=None): spec's initial-state fields, or the vehicle's own. */
PyObject* world_reset_vehicle(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id;
    if (!check_args(n, 1, 2, "reset_vehicle") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    fsim_vehicle_spec spec;
    const fsim_vehicle_spec* p = NULL;
    if (n == 2 && args[1] != Py_None) {
        fsim_vehicle_spec_init(&spec);
        if (fsim_py_set_fields(args[1], &spec, spec_fields, COUNT(spec_fields), "vehicle") < 0) return NULL;
        p = &spec;
    }
    int rc;
    *self->busy = 1;
    Py_BEGIN_ALLOW_THREADS
    rc = fsim_world_reset_vehicle(self->world, id, p);
    Py_END_ALLOW_THREADS
    *self->busy = 0;
    if (rc != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

PyObject* world_find_vehicle(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    if (!check_args(n, 1, 1, "find_vehicle")) return NULL;
    const char* name = as_str(args[0], "name");
    if (!name) return NULL;
    return PyLong_FromUnsignedLong(fsim_world_find_vehicle(((WorldObject*)o)->world, name));
}

PyObject* world_vehicle_ids(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    (void)args;
    if (!check_args(n, 0, 0, "vehicle_ids")) return NULL;
    const uint32_t count = fsim_world_vehicle_ids(self->world, NULL, 0);
    PyObject* bytes = PyBytes_FromStringAndSize(NULL, (Py_ssize_t)count * 4);
    if (!bytes) return NULL;
    fsim_world_vehicle_ids(self->world, (uint32_t*)PyBytes_AsString(bytes), count);
    return bytes;
}

PyObject* world_vehicle_info(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id;
    if (!check_args(n, 1, 1, "vehicle_info") || !as_u32(args[0], &id)) return NULL;
    return Py_BuildValue("(ss)", fsim_vehicle_name(self->world, id), fsim_vehicle_type(self->world, id));
}
/* gather_states(ids uint32[n], out bytes[n * sizeof(state)], sensed) */
PyObject* world_gather_states(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    int sensed = 0;
    if (!check_args(n, 2, 3, "gather_states") || (n == 3 && !as_int(args[2], &sensed)) || !WORLD_IDLE(self)) return NULL;
    Py_buffer ids, out;
    if (!get_array(args[0], &ids, 0, "IL", 4, "gather_states ids")) return NULL;
    if (PyObject_GetBuffer(args[1], &out, PyBUF_C_CONTIGUOUS | PyBUF_WRITABLE) < 0) {
        PyBuffer_Release(&ids);
        PyErr_Clear();
        PyErr_SetString(PyExc_TypeError, "gather_states: out must be a writable C-contiguous array");
        return NULL;
    }
    const Py_ssize_t count = ids.len / 4;
    if (out.len != count * (Py_ssize_t)sizeof(fsim_vehicle_state)) {
        PyErr_Format(PyExc_ValueError, "gather_states: out holds %zd bytes, %zd vehicles need %zd", out.len, count,
                     count * (Py_ssize_t)sizeof(fsim_vehicle_state));
        PyBuffer_Release(&ids);
        PyBuffer_Release(&out);
        return NULL;
    }
    const int rc = fsim_world_gather_states(self->world, (const uint32_t*)ids.buf, (uint32_t)count, sensed, (fsim_vehicle_state*)out.buf);
    PyBuffer_Release(&ids);
    PyBuffer_Release(&out);
    if (rc != FSIM_OK) return fail();
    Py_RETURN_NONE;
}
PyObject* world_get_property(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id;
    if (!check_args(n, 2, 2, "get_property") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    const char* path = as_str(args[1], "property path");
    double v = 0.0;
    if (!path) return NULL;
    if (fsim_vehicle_get_property(self->world, id, path, &v) != FSIM_OK) return fail();
    return PyFloat_FromDouble(v);
}

PyObject* world_set_property(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id;
    if (!check_args(n, 3, 3, "set_property") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    const char* path = as_str(args[1], "property path");
    const double v = path ? PyFloat_AsDouble(args[2]) : 0.0;
    if (!path || (v == -1.0 && PyErr_Occurred())) return NULL;
    if (fsim_vehicle_set_property(self->world, id, path, v) != FSIM_OK) return fail();
    Py_RETURN_NONE;
}
PyObject* world_comm_create_node(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t address;
    if (!check_args(n, 1, 1, "comm_create_node") || !as_u32(args[0], &address) || !WORLD_IDLE(self)) return NULL;
    if (fsim_comm_create_node(self->world, address) != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

/* comm_send(from, to, channel, format, data: bytes-like) */
PyObject* world_comm_send(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t from, to, channel, format;
    if (!check_args(n, 5, 5, "comm_send") || !as_u32(args[0], &from) || !as_u32(args[1], &to) || !as_u32(args[2], &channel) ||
        !as_u32(args[3], &format) || !WORLD_IDLE(self))
        return NULL;
    Py_buffer data;
    if (PyObject_GetBuffer(args[4], &data, PyBUF_C_CONTIGUOUS) < 0) return NULL;
    const int rc = fsim_comm_send(self->world, from, to, channel, format, data.buf, (size_t)data.len);
    PyBuffer_Release(&data);
    if (rc != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

/* comm_inbox(node) -> [(from, to, channel, format, time_sent, time_delivered, bytes)] */
PyObject* world_comm_inbox(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t node;
    if (!check_args(n, 1, 1, "comm_inbox") || !as_u32(args[0], &node)) return NULL;
    const uint32_t count = fsim_comm_inbox_count(self->world, node);
    PyObject* list = PyList_New((Py_ssize_t)count);
    if (!list) return NULL;
    for (uint32_t i = 0; i < count; ++i) {
        fsim_message m;
        memset(&m, 0, sizeof m);
        if (fsim_comm_inbox_get(self->world, node, i, &m) != FSIM_OK) {
            Py_DECREF(list);
            return fail();
        }
        PyObject* t = Py_BuildValue("(IIIIddy#)", m.from, m.to, m.channel, m.format, m.time_sent, m.time_delivered,
                                    (const char*)m.bytes, (Py_ssize_t)m.length);
        if (!t) {
            Py_DECREF(list);
            return NULL;
        }
        PyList_SetItem(list, (Py_ssize_t)i, t);
    }
    return list;
}

PyObject* world_comm_set_medium(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    if (!check_args(n, 1, 2, "comm_set_medium") || !WORLD_IDLE(self)) return NULL;
    const char* medium = as_str(args[0], "medium id");
    fsim_py_params p;
    if (!medium || fsim_py_params_read(n == 2 ? args[1] : NULL, &p) < 0) {
        if (medium) fsim_py_params_free(&p);
        return NULL;
    }
    const int rc = fsim_comm_set_medium(self->world, medium, p.names, p.values, p.count);
    fsim_py_params_free(&p);
    if (rc != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

PyObject* world_comm_attach_protocol(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t node;
    if (!check_args(n, 2, 3, "comm_attach_protocol") || !as_u32(args[0], &node) || !WORLD_IDLE(self)) return NULL;
    const char* protocol = as_str(args[1], "protocol id");
    fsim_py_params p;
    if (!protocol || fsim_py_params_read(n == 3 ? args[2] : NULL, &p) < 0) {
        if (protocol) fsim_py_params_free(&p);
        return NULL;
    }
    const int rc = fsim_comm_attach_protocol(self->world, node, protocol, p.names, p.values, p.count);
    fsim_py_params_free(&p);
    if (rc != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

PyObject* world_comm_attach_udp_bridge(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t node, local, remote;
    if (!check_args(n, 4, 4, "comm_attach_udp_bridge") || !as_u32(args[0], &node) || !as_u32(args[1], &local) ||
        !as_u32(args[3], &remote) || !WORLD_IDLE(self))
        return NULL;
    const char* host = as_str(args[2], "remote host");
    if (!host) return NULL;
    if (fsim_comm_attach_udp_bridge(self->world, node, (uint16_t)local, host, (uint16_t)remote) != FSIM_OK) return fail();
    Py_RETURN_NONE;
}
PyObject* world_capsule(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    (void)args;
    if (!check_args(n, 0, 0, "_capsule")) return NULL;
    return PyCapsule_New(&((WorldObject*)o)->ref, FSIM_PY_WORLD_CAPSULE, NULL);
}

PyObject* world_borrowed_flag(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    (void)args;
    if (!check_args(n, 0, 0, "borrowed")) return NULL;
    return PyBool_FromLong(((WorldObject*)o)->owner != NULL);
}

static PyObject* double_tuple(const double* values, Py_ssize_t count) {
    PyObject* t = PyTuple_New(count);
    if (!t) return NULL;
    for (Py_ssize_t i = 0; i < count; ++i) {
        PyObject* v = PyFloat_FromDouble(values[i]);
        if (!v) {
            Py_DECREF(t);
            return NULL;
        }
        PyTuple_SetItem(t, i, v);
    }
    return t;
}

static PyObject* carrier_state_tuple(const fsim_carrier_state* s) {
    PyObject* pos = double_tuple(s->position_ecef, 3);
    PyObject* vned = double_tuple(s->velocity_ned_ms, 3);
    PyObject* vecef = double_tuple(s->velocity_ecef_ms, 3);
    PyObject* rned = double_tuple(s->rotation_ship_to_ned, 9);
    PyObject* recef = double_tuple(s->rotation_ship_to_ecef, 9);
    if (!pos || !vned || !vecef || !rned || !recef) {
        Py_XDECREF(pos);
        Py_XDECREF(vned);
        Py_XDECREF(vecef);
        Py_XDECREF(rned);
        Py_XDECREF(recef);
        return NULL;
    }
    return Py_BuildValue(
        "(IsddddNdddddNNNNiOddd)",
        s->id, s->name ? s->name : "", s->sim_time_s, s->latitude_rad, s->longitude_rad, s->altitude_msl_m,
        pos, s->roll_rad, s->pitch_rad, s->yaw_rad, s->steady_heading_rad, s->steady_speed_ms,
        vned, vecef, rned, recef,
        (int)s->sea_state, s->foul_deck ? Py_True : Py_False,
        s->significant_wave_height_m, s->deck_height_msl_m, s->angled_deck_deg);
}

/* add_carrier(name, lat_rad, lon_rad, heading_rad, speed_ms, sea_state, wave_dir_rad, seed) -> carrier_id */
PyObject* world_add_carrier(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    double vals[4];
    double wave_dir = 0.0;
    int sea_state = 3;
    uint64_t seed = 0x43564E3738ull;
    if (!check_args(n, 5, 8, "add_carrier") || !WORLD_IDLE(self)) return NULL;
    const char* name = as_str(args[0], "name");
    if (!name || !as_doubles(args, 1, 4, vals)) return NULL;
    if (n >= 6 && !as_int(args[5], &sea_state)) return NULL;
    if (n >= 7) {
        wave_dir = PyFloat_AsDouble(args[6]);
        if (wave_dir == -1.0 && PyErr_Occurred()) return NULL;
    } else {
        wave_dir = vals[2];
    }
    if (n >= 8 && !as_u64(args[7], &seed)) return NULL;
    fsim_carrier_spec spec;
    fsim_carrier_spec_init(&spec);
    spec.name = name;
    spec.latitude_rad = vals[0];
    spec.longitude_rad = vals[1];
    spec.heading_rad = vals[2];
    spec.speed_ms = vals[3];
    spec.sea_state = sea_state;
    spec.wave_direction_rad = wave_dir;
    spec.seed = seed;
    uint32_t id = 0;
    if (fsim_world_add_carrier(self->world, &spec, &id) != FSIM_OK) return fail();
    return PyLong_FromUnsignedLong(id);
}

PyObject* world_remove_carrier(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "remove_carrier") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    return PyBool_FromLong(fsim_world_remove_carrier(self->world, id) == FSIM_OK);
}

PyObject* world_carriers(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    (void)args;
    if (!check_args(n, 0, 0, "carriers")) return NULL;
    const uint32_t count = fsim_world_carrier_count(self->world);
    PyObject* list = PyList_New(0);
    if (!list) return NULL;
    for (uint32_t i = 0; i < count; ++i) {
        fsim_carrier_state st;
        fsim_carrier_state_init(&st);
        if (fsim_world_carrier_at(self->world, i, &st) != FSIM_OK) {
            Py_DECREF(list);
            return fail();
        }
        PyObject* item = carrier_state_tuple(&st);
        if (!item || PyList_Append(list, item) < 0) {
            Py_XDECREF(item);
            Py_DECREF(list);
            return NULL;
        }
        Py_DECREF(item);
    }
    return list;
}

PyObject* world_carrier_state(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "carrier_state") || !as_u32(args[0], &id)) return NULL;
    fsim_carrier_state st;
    fsim_carrier_state_init(&st);
    const int rc = fsim_world_carrier_state(self->world, id, &st);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    if (rc != FSIM_OK) Py_RETURN_NONE;
    return carrier_state_tuple(&st);
}

PyObject* world_carrier_overlay(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "carrier_overlay") || !as_u32(args[0], &id)) return NULL;
    fsim_carrier_overlay ov;
    fsim_carrier_overlay_init(&ov);
    const int rc = fsim_world_carrier_overlay(self->world, id, &ov);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    if (rc != FSIM_OK) Py_RETURN_NONE;
    PyObject* we = PyTuple_New(4);
    PyObject* wh = PyTuple_New(4);
    PyObject* wt = double_tuple(ov.wire_tension_n, 4);
    PyObject* cf = PyTuple_New(4);
    PyObject* cp = double_tuple(ov.catapult_shuttle_progress, 4);
    if (!we || !wh || !wt || !cf || !cp) {
        Py_XDECREF(we); Py_XDECREF(wh); Py_XDECREF(wt); Py_XDECREF(cf); Py_XDECREF(cp);
        return NULL;
    }
    for (Py_ssize_t i = 0; i < 4; ++i) {
        PyObject* we_i = PyBool_FromLong(ov.wire_engaged[i] != 0);
        PyObject* cf_i = PyBool_FromLong(ov.catapult_firing[i] != 0);
        PyObject* pt = double_tuple(ov.wire_hook_ship_local[i], 3);
        if (!we_i || !cf_i || !pt) {
            Py_XDECREF(we_i); Py_XDECREF(cf_i); Py_XDECREF(pt);
            Py_DECREF(we); Py_DECREF(wh); Py_DECREF(wt); Py_DECREF(cf); Py_DECREF(cp);
            return NULL;
        }
        PyTuple_SetItem(we, i, we_i);
        PyTuple_SetItem(cf, i, cf_i);
        PyTuple_SetItem(wh, i, pt);
    }
    return Py_BuildValue("(INNNNNdOO)", ov.carrier_id, we, wh, wt, cf, cp, ov.meatball_norm,
                         ov.wave_off_lights ? Py_True : Py_False, ov.cut_lights ? Py_True : Py_False);
}

PyObject* world_arm_carrier_catapult(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    int cat_index = 0;
    double target_speed = 0.0;
    if (!check_args(n, 1, 3, "arm_carrier_catapult") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    if (n >= 2 && !as_int(args[1], &cat_index)) return NULL;
    if (n >= 3) {
        target_speed = PyFloat_AsDouble(args[2]);
        if (target_speed == -1.0 && PyErr_Occurred()) return NULL;
    }
    const int rc = fsim_world_arm_carrier_catapult(self->world, id, cat_index, target_speed);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    return PyBool_FromLong(rc == FSIM_OK);
}

PyObject* world_fire_carrier_catapult(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "fire_carrier_catapult") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    const int rc = fsim_world_fire_carrier_catapult(self->world, id);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    return PyBool_FromLong(rc == FSIM_OK);
}

PyObject* world_set_carrier_hook(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    int deploy = 1, immediate = 0;
    if (!check_args(n, 2, 3, "set_carrier_hook") || !as_u32(args[0], &id) || !as_int(args[1], &deploy) || !WORLD_IDLE(self)) return NULL;
    if (n >= 3 && !as_int(args[2], &immediate)) return NULL;
    const int rc = fsim_world_set_carrier_hook(self->world, id, deploy, immediate);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    return PyBool_FromLong(rc == FSIM_OK);
}

PyObject* world_release_carrier_arrestment(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "release_carrier_arrestment") || !as_u32(args[0], &id) || !WORLD_IDLE(self)) return NULL;
    const int rc = fsim_world_release_carrier_arrestment(self->world, id);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    return PyBool_FromLong(rc == FSIM_OK);
}

PyObject* world_carrier_deck_telemetry(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "carrier_deck_telemetry") || !as_u32(args[0], &id)) return NULL;
    fsim_carrier_deck_telemetry tel;
    fsim_carrier_deck_telemetry_init(&tel);
    const int rc = fsim_world_carrier_deck_telemetry(self->world, id, &tel);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    if (rc != FSIM_OK) Py_RETURN_NONE;
    return Py_BuildValue("(IiiddddididdddOO)",
                         tel.carrier_id, (int)tel.catapult_phase, (int)tel.catapult_index,
                         tel.catapult_stroke_m, tel.catapult_force_n, tel.catapult_peak_g, tel.catapult_end_airspeed_ms,
                         (int)tel.arrest_phase, tel.hook_deployed01, (int)tel.wire_caught,
                         tel.wire_runout_m, tel.wire_cable_tension_n, tel.wire_peak_g, tel.relative_deck_speed_ms,
                         tel.bolter_detected ? Py_True : Py_False, tel.on_carrier_deck ? Py_True : Py_False);
}

PyObject* world_publish_now(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    (void)args;
    if (!check_args(n, 0, 0, "publish_now") || !WORLD_IDLE(self)) return NULL;
    if (fsim_world_publish_now(self->world) != FSIM_OK) return fail();
    Py_RETURN_NONE;
}

PyObject* world_set_refuel_probe(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    int extend = 1;
    if (!check_args(n, 2, 2, "set_refuel_probe") || !as_u32(args[0], &id) || !as_int(args[1], &extend) || !WORLD_IDLE(self))
        return NULL;
    const int rc = fsim_vehicle_set_refuel_probe(self->world, id, extend);
    if (rc == FSIM_NOT_ALLOWED) return fail();
    return PyBool_FromLong(rc == FSIM_OK);
}

PyObject* world_refuel_probe_status(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "refuel_probe_status") || !as_u32(args[0], &id)) return NULL;
    double pos = 0.0;
    int32_t damaged = 0;
    const int rc = fsim_vehicle_refuel_probe_status(self->world, id, &pos, &damaged);
    if (rc != FSIM_OK) return fail();
    return Py_BuildValue("(dO)", pos, damaged ? Py_True : Py_False);
}

PyObject* world_refuel_visual_cue(PyObject* o, PyObject* const* args, Py_ssize_t n) {
    WorldObject* self = (WorldObject*)o;
    uint32_t id = 0;
    if (!check_args(n, 1, 1, "refuel_visual_cue") || !as_u32(args[0], &id)) return NULL;
    fsim_refuel_visual_cue_v1 cue;
    fsim_refuel_visual_cue_v1_init(&cue);
    const int rc = fsim_vehicle_refuel_visual_cue_v1(self->world, id, &cue);
    if (rc != FSIM_OK) return fail();
    PyObject* pivot = double_tuple(cue.tanker_pivot_rel_body_m, 3);
    PyObject* target = double_tuple(cue.target_rel_body_m, 3);
    if (!pivot || !target) {
        Py_XDECREF(pivot);
        Py_XDECREF(target);
        return NULL;
    }
    return Py_BuildValue("(OiidNNddiiOO)",
                         cue.visible ? Py_True : Py_False,
                         (int)cue.method,
                         (int)cue.rig_state,
                         cue.sample_time_s,
                         pivot,
                         target,
                         cue.tanker_heading_rel_rad,
                         cue.range_m,
                         (int)cue.pdl_up_down,
                         (int)cue.pdl_fwd_aft,
                         cue.pdl_visible ? Py_True : Py_False,
                         cue.rim_strike_warning ? Py_True : Py_False);
}

PyObject* mod_ipc_list_worlds(PyObject* m, PyObject* const* args, Py_ssize_t n) {
    (void)m;
    (void)args;
    if (!check_args(n, 0, 0, "ipc_list_worlds")) return NULL;
    const uint32_t total = fsim_ipc_list_worlds(NULL, 0u);
    PyObject* list = PyList_New(0);
    if (!list) return NULL;
    if (total == 0u) return list;
    fsim_ipc_world_info* buf = (fsim_ipc_world_info*)PyMem_Malloc(sizeof(fsim_ipc_world_info) * (size_t)total);
    if (!buf) {
        Py_DECREF(list);
        return PyErr_NoMemory();
    }
    const uint32_t actual = fsim_ipc_list_worlds(buf, total);
    const uint32_t count = actual < total ? actual : total;
    for (uint32_t i = 0; i < count; ++i) {
        PyObject* item = Py_BuildValue("(sKLO)", buf[i].name, (unsigned long long)buf[i].pid,
                                       (long long)buf[i].created_wall_ns, buf[i].alive ? Py_True : Py_False);
        if (!item || PyList_Append(list, item) < 0) {
            Py_XDECREF(item);
            PyMem_Free(buf);
            Py_DECREF(list);
            return NULL;
        }
        Py_DECREF(item);
    }
    PyMem_Free(buf);
    return list;
}
