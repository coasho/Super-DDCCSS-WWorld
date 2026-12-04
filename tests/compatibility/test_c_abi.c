/* The C ABI must be consumable from plain C: this file is compiled as C99. */
#include "fsim/fsim_c.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            fprintf(stderr, "%s:%d: check failed: %s (%s)\n", __FILE__, __LINE__, #cond, fsim_last_error()); \
            return 1;                                                                                \
        }                                                                                            \
    } while (0)

int main(int argc, char** argv) {
    fsim_options opt;
    fsim_buffers buf;
    fsim_vecenv* env = NULL;
    float* actions;
    float* first;
    const float* obs0;
    size_t n, i, k;

    CHECK(fsim_abi_version() == FSIM_ABI_VERSION);
    CHECK(strlen(fsim_version()) > 0);
    CHECK(strncmp(fsim_version(), "1.", 2) == 0);

    fsim_options_init(&opt);
    CHECK(opt.struct_size == sizeof(fsim_options));
    opt.num_envs = 2;
    opt.vehicles_per_env = 2;
    opt.workers = 2;
    opt.seed = 42;
    opt.max_episode_steps = 6;
    if (argc > 1) opt.jsbsim_root = argv[1];

    /* Bad arguments are reported, not crashed on. */
    CHECK(fsim_vecenv_create(NULL, &env) == FSIM_INVALID_ARGUMENT);
    CHECK(strlen(fsim_last_error()) > 0);
    opt.aircraft = "no_such_aircraft";
    CHECK(fsim_vecenv_create(&opt, &env) != FSIM_OK);
    CHECK(env == NULL);
    opt.aircraft = "c172x";

    CHECK(fsim_vecenv_create(&opt, &env) == FSIM_OK);
    CHECK(env != NULL);
    CHECK(strlen(fsim_last_error()) == 0);

    memset(&buf, 0, sizeof buf);
    buf.struct_size = sizeof buf;
    CHECK(fsim_vecenv_buffers(env, &buf) == FSIM_OK);
    CHECK(buf.num_envs == 2 && buf.vehicles_per_env == 2);
    CHECK(buf.observation_size == 20 && buf.action_size == 4);
    CHECK(buf.observations && buf.rewards && buf.terminated && buf.truncated && buf.final_observations && buf.episode_steps);
    CHECK(fabs(buf.agent_step_seconds - 4.0 / 120.0) < 1e-12);
    CHECK(strcmp(fsim_vecenv_observation_name(env, 0), "alt_msl_km") == 0);
    CHECK(strcmp(fsim_vecenv_action_name(env, 3), "throttle") == 0);
    CHECK(strcmp(fsim_vecenv_observation_name(env, 999), "") == 0);

    n = (size_t)buf.num_envs * buf.vehicles_per_env;
    first = (float*)malloc(n * buf.observation_size * sizeof(float));
    memcpy(first, buf.observations, n * buf.observation_size * sizeof(float));

    actions = (float*)calloc(n * buf.action_size, sizeof(float));
    CHECK(fsim_vecenv_step(env, actions, 1) == FSIM_INVALID_ARGUMENT);
    for (k = 0; k < 6; ++k) CHECK(fsim_vecenv_step(env, actions, n * buf.action_size) == FSIM_OK);
    CHECK(fsim_vecenv_buffers(env, &buf) == FSIM_OK);
    CHECK(buf.episode_steps[0] == 6 && buf.episode_steps[1] == 6);
    for (i = 0; i < n; ++i) CHECK(buf.truncated[i] == 1);
    CHECK(fsim_vecenv_vehicle_steps(env) == n * 6 * 4);

    /* Buffers are stable pointers across steps. */
    obs0 = buf.observations;
    CHECK(fsim_vecenv_step(env, actions, n * buf.action_size) == FSIM_OK);
    CHECK(fsim_vecenv_buffers(env, &buf) == FSIM_OK);
    CHECK(buf.observations == obs0);
    CHECK(buf.episode_steps[0] == 0);

    /* the action's ranges: the aircraft's own where its profile narrows them (1.4) */
    CHECK(fsim_vecenv_set_action_ranges(env, "aircraft") == FSIM_OK);
    CHECK(fsim_vecenv_set_action_ranges(env, "roomy") != FSIM_OK);
    CHECK(fsim_vecenv_set_action_ranges(env, NULL) != FSIM_OK);
    CHECK(fsim_vecenv_set_action_ranges(env, "fixed") == FSIM_OK);

    /* reset with the same seed reproduces the first observations (JSBSim's
     * IC solver leaves ~1e-16 residue from the previous state, so not bit-exact). */
    CHECK(fsim_vecenv_reset(env, 42) == FSIM_OK);
    CHECK(fsim_vecenv_buffers(env, &buf) == FSIM_OK);
    for (i = 0; i < n * buf.observation_size; ++i) CHECK(fabs((double)first[i] - (double)buf.observations[i]) < 1e-6);

    fsim_vecenv_destroy(env);
    fsim_vecenv_destroy(NULL);
    free(actions);
    free(first);

    /* Same-step auto-reset (Stable-Baselines3): the step that ends an episode
     * already returns the next one's first observation, and the step after it
     * is an ordinary one rather than an ignored reset. */
    {
        uint32_t ids[4];
        const char* id0;
        CHECK(fsim_vecenv_create(&opt, &env) == FSIM_OK);
        CHECK(fsim_vecenv_autoreset(env) == FSIM_AUTORESET_NEXT_STEP);
        CHECK(fsim_vecenv_set_autoreset(env, 7) == FSIM_INVALID_ARGUMENT);
        CHECK(fsim_vecenv_set_autoreset(env, FSIM_AUTORESET_SAME_STEP) == FSIM_OK);
        CHECK(fsim_vecenv_autoreset(env) == FSIM_AUTORESET_SAME_STEP);
        CHECK(fsim_vecenv_buffers(env, &buf) == FSIM_OK);
        n = (size_t)buf.num_envs * buf.vehicles_per_env;
        actions = (float*)calloc(n * buf.action_size, sizeof(float));
        for (k = 0; k < 6; ++k) CHECK(fsim_vecenv_step(env, actions, n * buf.action_size) == FSIM_OK);
        CHECK(fsim_vecenv_buffers(env, &buf) == FSIM_OK);
        for (i = 0; i < n; ++i) CHECK(buf.truncated[i] == 1);   /* flags of the step that ended it */
        CHECK(buf.episode_steps[0] == 0);                       /* ... and already a new episode */
        {
            double diff = 0.0;
            for (i = 0; i < buf.observation_size; ++i) diff += fabs((double)buf.observations[i] - (double)buf.final_observations[i]);
            CHECK(diff > 1e-3); /* the first observation of the new episode, not the last of the old */
        }
        CHECK(fsim_vecenv_step(env, actions, n * buf.action_size) == FSIM_OK);
        CHECK(fsim_vecenv_buffers(env, &buf) == FSIM_OK);
        CHECK(buf.episode_steps[0] == 1); /* no step swallowed by a reset */
        CHECK(buf.truncated[0] == 0 && buf.rewards[0] != 0.0f);
        /* Batch order as world ids, for the world calls on the batch's world. */
        CHECK(fsim_vecenv_vehicle_ids(env, ids, 4) == 4);
        CHECK(fsim_vecenv_vehicle_ids(env, NULL, 0) == 4);
        CHECK(strcmp(fsim_vehicle_name(fsim_vecenv_world(env), ids[3]), "env1/1") == 0);
        fsim_vecenv_destroy(env);
        free(actions);
        /* What can be named in fsim_options. */
        id0 = fsim_registered_id(FSIM_REGISTRY_TASK, 0);
        CHECK(strlen(id0) > 0);
        CHECK(strlen(fsim_registered_id(FSIM_REGISTRY_ACTION, 0)) > 0);
        CHECK(strcmp(fsim_registered_id(FSIM_REGISTRY_OBSERVATION, 9999), "") == 0);
        CHECK(strcmp(fsim_registered_id(42, 0), "") == 0);
    }

    /* --- World / vehicle API ------------------------------------------------ */
    {
        fsim_world_options wo;
        fsim_world* world = NULL;
        fsim_vehicle_spec spec;
        uint32_t a = 0, b = 0, ids[4], count;
        const fsim_vehicle_state* st;
        fsim_attitude_command att;
        fsim_behavior_command beh;
        fsim_environment env;
        fsim_message msg;
        const char* pnames[] = {"range_m"};
        double pvalues[] = {150.0};
        const char* enames[] = {"position_sigma_m"};
        double evalues[] = {2.0};
        double prop;

        fsim_world_options_init(&wo);
        wo.name = "c-abi-test";
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.publish = 0;
        if (argc > 1) wo.jsbsim_root = argv[1];
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        CHECK(world != NULL);
        CHECK(fsim_world_published(world) == 0);

        fsim_vehicle_spec_init(&spec);
        spec.name = "alpha";
        spec.altitude_msl_m = 1500.0;
        spec.airspeed_ms = 60.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &a) == FSIM_OK);
        CHECK(fsim_world_focus_viewer(world, a) == FSIM_INVALID_ARGUMENT); /* (1.47: unpublished, no viewer follows it) */
        CHECK(a != 0);
        spec.name = "bravo";
        spec.longitude_deg += 0.02;
        CHECK(fsim_world_create_vehicle(world, &spec, &b) == FSIM_OK);
        CHECK(b != 0 && b != a);
        spec.name = "alpha"; /* duplicate */
        CHECK(fsim_world_create_vehicle(world, &spec, &count) != FSIM_OK);
        CHECK(fsim_world_vehicle_count(world) == 2);
        CHECK(fsim_world_vehicle_ids(world, ids, 4) == 2);
        CHECK(fsim_world_find_vehicle(world, "bravo") == b);
        CHECK(strcmp(fsim_vehicle_name(world, a), "alpha") == 0);
        CHECK(strcmp(fsim_vehicle_type(world, a), "jsbsim:c172x") == 0);

        st = fsim_vehicle_state_ptr(world, a);
        CHECK(st != NULL);
        CHECK(fabs(st->altitude_msl_m - 1500.0) < 1.0);

        att.roll_rad = 0.3; att.pitch_rad = 0.03; att.heading_rad = fsim_hold(); att.max_bank_rad = 0.785; att.throttle = fsim_hold(); att.airspeed_ms = 60.0;
        CHECK(fsim_vehicle_command_attitude(world, a, &att) == FSIM_OK);
        CHECK(fsim_vehicle_active_level(world, a) == FSIM_LEVEL_ATTITUDE);
        memset(&beh, 0, sizeof beh);
        beh.id = "pursuit";
        beh.target = a;
        beh.param_names = pnames; beh.param_values = pvalues; beh.param_count = 1;
        CHECK(fsim_vehicle_command_behavior(world, b, &beh) == FSIM_OK);
        CHECK(fsim_vehicle_active_level(world, b) == FSIM_LEVEL_BEHAVIOR);
        beh.id = "no_such_behaviour";
        CHECK(fsim_vehicle_command_behavior(world, b, &beh) == FSIM_INVALID_ARGUMENT); /* refused, previous command kept */
        CHECK(strstr(fsim_last_error(), "unknown_capability") != NULL);
        CHECK(fsim_vehicle_active_level(world, b) == FSIM_LEVEL_BEHAVIOR);
        CHECK(fsim_vehicle_use_controller(world, a, FSIM_LEVEL_ATTITUDE, "pid_attitude") == FSIM_OK);
        CHECK(fsim_vehicle_use_controller(world, a, FSIM_LEVEL_ATTITUDE, "nope") != FSIM_OK);
        CHECK(fsim_vehicle_set_controller_parameter(world, a, FSIM_LEVEL_ATTITUDE, "roll.kp", 2.5) == FSIM_OK);
        CHECK(fsim_vehicle_set_controller_parameter(world, a, FSIM_LEVEL_ATTITUDE, "nope", 2.5) != FSIM_OK);
        {
            double kp = 0.0;
            CHECK(fsim_vehicle_controller_parameter(world, a, FSIM_LEVEL_ATTITUDE, "roll.kp", &kp) == FSIM_OK);
            CHECK(kp == 2.5);
            CHECK(fsim_vehicle_controller_parameter(world, a, FSIM_LEVEL_ATTITUDE, "pitch.kp", &kp) == FSIM_OK);
            CHECK(kp == 2.5); /* the c172x keeps the shared default */
            CHECK(fsim_vehicle_controller_parameter(world, a, FSIM_LEVEL_ATTITUDE, "nope", &kp) != FSIM_OK);
            CHECK(fsim_vehicle_controller_parameter(world, a, FSIM_LEVEL_ATTITUDE, "roll.kp", NULL) != FSIM_OK);
        }

        CHECK(fsim_vehicle_add_effect(world, b, "gaussian_sensor_noise", enames, evalues, 1) == FSIM_OK);
        CHECK(fsim_vehicle_add_effect(world, 0, "wind_gusts", NULL, NULL, 0) == FSIM_OK);
        CHECK(fsim_vehicle_add_effect(world, b, "no_such_effect", NULL, NULL, 0) != FSIM_OK);

        env.struct_size = sizeof env;
        CHECK(fsim_world_get_environment(world, &env) == FSIM_OK);
        env.wind_direction_deg = 180.0;
        env.wind_speed_ms = 5.0;
        CHECK(fsim_world_set_environment(world, &env) == FSIM_OK);

        CHECK(fsim_comm_attach_protocol(world, a, "beacon", NULL, NULL, 0) == FSIM_OK);
        CHECK(fsim_comm_send(world, b, a, 4, 1, "hi", 2) == FSIM_OK);
        CHECK(fsim_comm_set_medium(world, "link", NULL, NULL, 0) == FSIM_OK);

        CHECK(fsim_world_step(world, 90) == FSIM_OK); /* 3 s */
        CHECK(fabs(fsim_world_time(world) - 3.0) < 1e-9);
        CHECK(fsim_world_vehicle_steps(world) == 2 * 90 * 4);
        st = fsim_vehicle_state_ptr(world, a);
        CHECK(st->euler_rad[0] > 0.1); /* rolling right as commanded */
        CHECK(fsim_vehicle_sensed_ptr(world, b) != NULL);
        CHECK(fsim_vehicle_get_property(world, a, "atmosphere/wind-north-fps", &prop) == FSIM_OK);
        CHECK(prop > 10.0); /* wind from the south blows north: +5 m/s = +16.4 ft/s */
        CHECK(fsim_vehicle_get_property(world, a, "no/such/property", &prop) != FSIM_OK);
        CHECK(fsim_comm_inbox_get(world, a, 999, &msg) != FSIM_OK);

        /* A write that runs model code which fails - JSBSim asked to trim an
         * aircraft at 3 m/s throws - is reported, and the process lives on. */
        {
            uint32_t slow = 0;
            spec.name = "too-slow";
            spec.airspeed_ms = 3.0;
            CHECK(fsim_world_create_vehicle(world, &spec, &slow) == FSIM_OK);
            CHECK(fsim_vehicle_set_property(world, slow, "simulation/do_simple_trim", 1.0) == FSIM_ERROR);
            CHECK(strstr(fsim_last_error(), "do_simple_trim") != NULL);
            CHECK(fsim_world_remove_vehicle(world, slow) == FSIM_OK);
            spec.airspeed_ms = 60.0;
        }

        /* A state pointer holds while its vehicle lives, however many vehicles
         * are created after it: bindings keep views on it (the Python SDK's
         * are zero-copy), and a growing store used to move it at 3, 5, 9, 17. */
        {
            char extra[32];
            const fsim_vehicle_state* held = fsim_vehicle_state_ptr(world, a);
            const double before = held->sim_time;
            uint32_t e = 0;
            for (k = 0; k < 20; ++k) {
                snprintf(extra, sizeof extra, "extra-%u", (unsigned)k);
                spec.name = extra;
                CHECK(fsim_world_create_vehicle(world, &spec, &e) == FSIM_OK);
            }
            CHECK(fsim_vehicle_state_ptr(world, a) == held);
            CHECK(fsim_world_step(world, 1) == FSIM_OK);
            CHECK(held->sim_time > before);
        }

        /* Batched calls: one call for many vehicles. */
        {
            fsim_vehicle_state gathered[3];
            uint32_t some[3];
            double rows[2 * 7]; /* two attitude commands, 7 doubles apart */
            some[0] = a; some[1] = b; some[2] = fsim_world_find_vehicle(world, "extra-3");
            CHECK(fsim_world_gather_states(world, some, 3, 0, gathered) == FSIM_OK);
            CHECK(memcmp(&gathered[0], fsim_vehicle_state_ptr(world, a), sizeof(fsim_vehicle_state)) == 0);
            CHECK(memcmp(&gathered[2], fsim_vehicle_state_ptr(world, some[2]), sizeof(fsim_vehicle_state)) == 0);
            CHECK(fsim_world_gather_states(world, some, 3, 1, gathered) == FSIM_OK);
            CHECK(memcmp(&gathered[1], fsim_vehicle_sensed_ptr(world, b), sizeof(fsim_vehicle_state)) == 0);
            some[1] = 99999;
            CHECK(fsim_world_gather_states(world, some, 3, 0, gathered) == FSIM_INVALID_ARGUMENT);
            CHECK(gathered[1].sim_time == 0.0 && gathered[2].sim_time > 0.0); /* the rest are still filled */

            CHECK(fsim_command_field_count(FSIM_LEVEL_ACTUATOR) == 8);
            CHECK(fsim_command_field_count(FSIM_LEVEL_POSITION) == 5);
            CHECK(fsim_command_field_count(FSIM_LEVEL_BEHAVIOR) == 0);
            for (i = 0; i < 2; ++i) {
                double* r = rows + i * 7;
                r[0] = -0.2; r[1] = 0.02; r[2] = fsim_hold(); r[3] = 0.6; r[4] = fsim_hold(); r[5] = 55.0; r[6] = 12345.0;
            }
            some[1] = b;
            CHECK(fsim_world_command_batch(world, FSIM_LEVEL_ATTITUDE, some + 1, 2, rows, 7) == FSIM_OK);
            CHECK(fsim_vehicle_active_level(world, b) == FSIM_LEVEL_ATTITUDE);
            CHECK(fsim_vehicle_active_level(world, some[2]) == FSIM_LEVEL_ATTITUDE);
            CHECK(fsim_world_command_batch(world, FSIM_LEVEL_ATTITUDE, some, 2, rows, 3) == FSIM_INVALID_ARGUMENT); /* stride too short */
            CHECK(fsim_world_command_batch(world, FSIM_LEVEL_BEHAVIOR, some, 2, rows, 0) == FSIM_INVALID_ARGUMENT);
            some[0] = 99999;
            CHECK(fsim_world_command_batch(world, FSIM_LEVEL_ATTITUDE, some, 2, rows, 7) == FSIM_INVALID_ARGUMENT);
            CHECK(fsim_world_step(world, 30) == FSIM_OK); /* 1 s */
            CHECK(fsim_vehicle_state_ptr(world, some[2])->euler_rad[0] < -0.05); /* banking left as commanded */
        }

        CHECK(fsim_world_reset_vehicle(world, a, NULL) == FSIM_OK);
        CHECK(fsim_world_remove_vehicle(world, b) == FSIM_OK);
        CHECK(fsim_world_remove_vehicle(world, b) != FSIM_OK);
        CHECK(fsim_world_vehicle_count(world) == 21);
        fsim_world_destroy(world);
        fsim_world_destroy(NULL);
    }
    /* Scenario files. */
    {
        fsim_scenario* sc = NULL;
        fsim_world_options wo;
        fsim_world* world = NULL;
        uint32_t ids[8];
        size_t count = 0;
        const char* json =
            "{ \"world\": { \"name\": \"c-scenario\", \"publish\": false, \"workers\": 1, \"pin_workers\": false },"
            "  \"environment\": { \"wind\": { \"direction_deg\": 180, \"speed_ms\": 5 } },"
            "  \"vehicles\": [ { \"name\": \"v\", \"count\": 2, \"initial\": { \"alt_msl_m\": 1200, \"heading_deg\": 45, \"airspeed_ms\": 60 },"
            "                   \"command\": { \"level\": \"attitude\", \"pitch_deg\": 3 } } ] }";
        CHECK(fsim_scenario_parse("{ \"vehicles\": [ { } ] }", "bad.json", &sc) != FSIM_OK);
        CHECK(sc == NULL);
        CHECK(strstr(fsim_last_error(), "bad.json") != NULL);
        CHECK(fsim_scenario_load("no/such/file.json", &sc) != FSIM_OK);
        CHECK(fsim_scenario_parse(json, "inline.json", &sc) == FSIM_OK);
        CHECK(fsim_scenario_vehicle_count(sc) == 2);
        fsim_world_options_init(&wo);
        CHECK(fsim_scenario_world_options(sc, &wo) == FSIM_OK);
        CHECK(strcmp(wo.name, "c-scenario") == 0);
        CHECK(wo.publish == 0);
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        CHECK(fsim_scenario_apply(world, sc, ids, 8, &count) == FSIM_OK);
        CHECK(count == 2);
        CHECK(fsim_world_find_vehicle(world, "v-2") == ids[1]);
        CHECK(fsim_world_step(world, 10) == FSIM_OK);
        CHECK(fsim_vehicle_state_ptr(world, ids[0]) != NULL);
        CHECK(fabs(fsim_vehicle_state_ptr(world, ids[0])->altitude_msl_m - 1200.0) < 30.0);
        fsim_scenario_destroy(sc);
        fsim_scenario_destroy(NULL);
        fsim_world_destroy(world);
    }
    /* Recordings: write one through a world, read it back. */
    {
        fsim_world_options wo;
        fsim_world* world = NULL;
        fsim_vehicle_spec spec;
        uint32_t id = 0, n = 0;
        fsim_recording* rec = NULL;
        const fsim_recorded_sample* samples;
        const fsim_recorded_event* events;
        char rec_path[512];
        char sidecar[544];
        const char* tmp_dir = getenv("TMP");
        if (!tmp_dir || !*tmp_dir) tmp_dir = getenv("TEMP");
        if (!tmp_dir || !*tmp_dir) tmp_dir = ".";
#ifdef _WIN32
        snprintf(rec_path, sizeof rec_path, "%s/fsim-c-abi-test-%d.fsrec", tmp_dir, _getpid());
#else
        snprintf(rec_path, sizeof rec_path, "%s/fsim-c-abi-test-%d.fsrec", tmp_dir, (int)getpid());
#endif
        fsim_world_options_init(&wo);
        wo.name = "c-record";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        wo.record_path = rec_path;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        fsim_vehicle_spec_init(&spec);
        spec.name = "rec";
        spec.altitude_msl_m = 1200.0;
        spec.airspeed_ms = 60.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &id) == FSIM_OK);
        CHECK(fsim_world_step(world, 12) == FSIM_OK);
        fsim_world_destroy(world);
        CHECK(fsim_recording_load("no-such.fsrec", &rec) != FSIM_OK);
        CHECK(fsim_recording_load(rec_path, &rec) == FSIM_OK);
        CHECK(fsim_recording_frame_count(rec) == 12);
        CHECK(strcmp(fsim_recording_world_name(rec), "c-record") == 0);
        CHECK(fsim_recording_frame_skip(rec) == 4);
        CHECK(fsim_recording_frame_time(rec, 11) > fsim_recording_frame_time(rec, 0));
        samples = fsim_recording_samples(rec, 5, &n);
        CHECK(samples != NULL && n == 1);
        CHECK(samples[0].slot == 0 && fabs(samples[0].state.altitude_msl_m - 1200.0) < 50.0);
        CHECK(samples[0].inputs.gear_down >= 0.0);
        events = fsim_recording_events(rec, 0, &n);
        CHECK(events != NULL && n == 1 && strcmp(events[0].name, "rec") == 0 && events[0].alive == 1);
        CHECK(fsim_recording_samples(rec, 99, &n) == NULL && n == 0);
        fsim_recording_destroy(rec);
        fsim_recording_destroy(NULL);
        remove(rec_path);
        snprintf(sidecar, sizeof sidecar, "%s.m15", rec_path); remove(sidecar);
        snprintf(sidecar, sizeof sidecar, "%s.tact", rec_path); remove(sidecar);
        snprintf(sidecar, sizeof sidecar, "%s.debris", rec_path); remove(sidecar);
        snprintf(sidecar, sizeof sidecar, "%s.vfx", rec_path); remove(sidecar);
    }
    /* A start's fuel (ABI 1.69): each tank the fraction of what it holds the spec gives - its design's own fill where it
       gives none, or where the caller's struct is from before the field; one shorter than the first there was is refused */
    {
        fsim_world_options wo;
        fsim_world* world = NULL;
        fsim_vehicle_spec spec;
        uint32_t full = 0, half = 0, old = 0, none = 0;
        double design;
        fsim_world_options_init(&wo);
        wo.name = "c-fuel";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        fsim_vehicle_spec_init(&spec);
        CHECK(spec.struct_size == sizeof spec && isnan(spec.fuel_fraction));
        spec.name = "full";
        spec.altitude_msl_m = 1500.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &full) == FSIM_OK);
        design = fsim_vehicle_state_ptr(world, full)->fuel_kg;
        CHECK(design > 0.0);
        spec.name = "half";
        spec.latitude_deg += 0.02;
        spec.fuel_fraction = 1.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &half) == FSIM_OK);
        {
            const double capacity = fsim_vehicle_state_ptr(world, half)->fuel_kg;
            CHECK(capacity >= design - 1e-6);
            spec.fuel_fraction = 0.5;
            CHECK(fsim_world_reset_vehicle(world, half, &spec) == FSIM_OK);
            CHECK(fabs(fsim_vehicle_state_ptr(world, half)->fuel_kg - 0.5 * capacity) < 1e-6 * capacity);
            CHECK(fsim_world_reset_vehicle(world, half, NULL) == FSIM_OK); /* (to the same start: its tanks as given) */
            CHECK(fabs(fsim_vehicle_state_ptr(world, half)->fuel_kg - 0.5 * capacity) < 1e-6 * capacity);
        }
        spec.name = "old";
        spec.latitude_deg += 0.02;
        spec.fuel_fraction = 0.1; /* (not read: past the size the caller gives) */
        spec.struct_size = (uint32_t)offsetof(fsim_vehicle_spec, fuel_fraction);
        CHECK(fsim_world_create_vehicle(world, &spec, &old) == FSIM_OK);
        CHECK(fabs(fsim_vehicle_state_ptr(world, old)->fuel_kg - design) < 1e-6 * design);
        spec.name = "none";
        spec.struct_size = (uint32_t)offsetof(fsim_vehicle_spec, control_divider);
        CHECK(fsim_world_create_vehicle(world, &spec, &none) == FSIM_INVALID_ARGUMENT);
        CHECK(fsim_world_reset_vehicle(world, old, &spec) == FSIM_INVALID_ARGUMENT);
        fsim_world_destroy(world);
    }
    /* The terrain read offline (ABI 1.46): a caller's struct from before it - its struct_size short of the field - still
       creates a world, one shorter still is refused; offline, a tile on no disk is no data (NaN), and nothing is fetched
       (its host does not exist: fetched, it would fail the same way, only slowly). */
    {
        fsim_world_options wo;
        fsim_world* world = NULL;
        double lat = 0.1, lon = 0.2, h = 0.0;
        fsim_world_options_init(&wo);
        CHECK(wo.terrain_offline == 0);
        wo.name = "c-offline";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        wo.struct_size = (uint32_t)offsetof(fsim_world_options, terrain_offline);
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        fsim_world_destroy(world);
        world = NULL;
        wo.struct_size = (uint32_t)offsetof(fsim_world_options, record_interval_s);
        CHECK(fsim_world_create(&wo, &world) == FSIM_INVALID_ARGUMENT);
        wo.struct_size = sizeof wo;
        wo.terrain = 1;
        wo.terrain_offline = 1;
        wo.terrain_url = "https://offline.invalid/t/{z}/{x}/{y}.png";
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        CHECK(fsim_world_terrain(world, 1, &lat, &lon, &h) == 0);
        CHECK(isnan(h));
        fsim_world_destroy(world);
    }
    /* Capabilities and activities (ABI 1.4), in a world of their own. */
    {
        fsim_world_options wo;
        fsim_world* world = NULL;
        fsim_vehicle_spec spec;
        fsim_attitude_command att;
        uint32_t a = 0, b = 0;
        fsim_world_options_init(&wo);
        wo.name = "c-capabilities";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        fsim_vehicle_spec_init(&spec);
        spec.name = "cap-a";
        spec.altitude_msl_m = 1500.0;
        spec.airspeed_ms = 55.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &a) == FSIM_OK);
        spec.name = "cap-b";
        spec.longitude_deg += 0.01;
        CHECK(fsim_world_create_vehicle(world, &spec, &b) == FSIM_OK);
        memset(&att, 0, sizeof att);
        att.roll_rad = 0.1; att.pitch_rad = 0.03; att.heading_rad = fsim_hold(); att.max_bank_rad = 0.785;
        att.throttle = fsim_hold(); att.airspeed_ms = 55.0;
        {
        /* Capabilities and activities (ABI 1.4) */
        fsim_capability_info ci;
        fsim_parameter_info pi;
        fsim_command_options co;
        fsim_command_result cr;
        fsim_activity_info ai;
        const uint32_t ncap = fsim_vehicle_capability_count(world, a);
        uint32_t c, attitude = ncap, velocity = ncap;
        int32_t availability = -1, why = -1;
        double climb[4], cruise[4], rows[8];
        fsim_activity_id acts[2], operator_id;
        climb[0] = 55.0; climb[1] = 1.0; climb[2] = fsim_hold(); climb[3] = fsim_hold();
        cruise[0] = 55.0; cruise[1] = 0.0; cruise[2] = fsim_hold(); cruise[3] = fsim_hold();

        CHECK(ncap >= 12);
        for (c = 0; c < ncap; ++c) {
            CHECK(fsim_vehicle_capability(world, a, c, &ci) == FSIM_OK);
            if (strcmp(ci.id, "fsim.flight.attitude") == 0) attitude = c;
            if (strcmp(ci.id, "fsim.flight.velocity") == 0) velocity = c;
        }
        CHECK(attitude < ncap);
        CHECK(fsim_vehicle_capability(world, a, attitude, &ci) == FSIM_OK);
        CHECK(ci.level == FSIM_LEVEL_ATTITUDE && ci.parameter_count == 6 && (ci.interactions & 2) != 0 && ci.terminating == 0);
        CHECK(ci.axis_groups == (1u | 2u | 4u)); /* lateral, pitch and thrust, apart */
        CHECK(fsim_vehicle_capability_parameter(world, a, attitude, 0, &pi) == FSIM_OK);
        CHECK(strcmp(pi.name, "roll_rad") == 0 && strcmp(pi.unit, "rad") == 0 && pi.optional == 1);
        CHECK(fsim_vehicle_capability(world, a, ncap, &ci) != FSIM_OK);
        CHECK(fsim_vehicle_capability_status(world, a, "fsim.guidance.hold", &availability, &why) == FSIM_OK);
        CHECK(availability == FSIM_AVAILABLE);

        fsim_command_options_init(&co);
        CHECK(co.struct_size == sizeof co && co.source == FSIM_SOURCE_POLICY && co.range == FSIM_RANGE_CLAMP);
        CHECK(fsim_vehicle_submit(world, a, FSIM_LEVEL_VELOCITY, climb, 4, &co, &cr) == FSIM_OK);
        CHECK(cr.status == FSIM_COMMAND_ACCEPTED && (uint32_t)(cr.activity >> 32) == a);
        acts[0] = cr.activity;
        CHECK(fsim_vehicle_submit(world, a, FSIM_LEVEL_VELOCITY, climb, 3, &co, &cr) != FSIM_OK); /* malformed: 4 fields */
        CHECK(fsim_vehicle_submit(world, b, FSIM_LEVEL_VELOCITY, cruise, 4, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
        acts[1] = cr.activity;
        CHECK(fsim_activity_get(world, acts[0], &ai) == FSIM_OK);
        CHECK(ai.state == FSIM_ACTIVITY_PENDING && strcmp(fsim_activity_state_name(ai.state), "pending") == 0);
        CHECK(fsim_world_step(world, 1) == FSIM_OK);
        CHECK(fsim_activity_get(world, acts[0], &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_ACTIVE && isnan(ai.end_time));
        CHECK(fsim_activity_update(world, acts[0], cruise, 4, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
        memcpy(rows, climb, sizeof climb);
        memcpy(rows + 4, cruise, sizeof cruise);
        CHECK(fsim_activity_update_batch(world, acts, 2, rows, 0) == FSIM_OK);
        /* ABI 1.5: every field, the rotorcraft's appended - which a wing has nothing for */
        CHECK(fsim_command_field_count(FSIM_LEVEL_VELOCITY) == 4 && fsim_command_field_count_full(FSIM_LEVEL_VELOCITY) == 6);
        CHECK(fsim_command_field_count_full(FSIM_LEVEL_ACCELERATION) == 6 && fsim_command_field_count_full(FSIM_LEVEL_POSITION) == 6);
        CHECK(fsim_command_field_count_full(FSIM_LEVEL_ATTITUDE) == 6 && fsim_command_field_count_full(FSIM_LEVEL_BEHAVIOR) == 0);
        CHECK(velocity < ncap && fsim_vehicle_capability_parameter(world, a, velocity, 4, &pi) == FSIM_OK);
        CHECK(strcmp(pi.name, "north_ms") == 0 && pi.unsupported == 1);
        CHECK(fsim_vehicle_capability_parameter(world, a, velocity, 0, &pi) == FSIM_OK && pi.unsupported == 0);
        {
            double full[12];
            int k;
            for (k = 0; k < 2; ++k) {
                full[6 * k + 0] = 55.0; full[6 * k + 1] = 0.0; full[6 * k + 2] = fsim_hold(); full[6 * k + 3] = fsim_hold();
                full[6 * k + 4] = fsim_hold(); full[6 * k + 5] = fsim_hold();
            }
            CHECK(fsim_activity_update(world, acts[0], full, 6, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_update(world, acts[0], full, 5, &cr) != FSIM_OK); /* malformed: 4 or 6 */
            CHECK(fsim_activity_update_batch_n(world, acts, 2, full, 0, 6) == FSIM_OK);
            CHECK(fsim_activity_update_batch_n(world, acts, 2, full, 6, 4) == FSIM_OK); /* the legacy width, rows 6 apart */
            CHECK(fsim_activity_update_batch_n(world, acts, 2, full, 6, 5) != FSIM_OK);
            full[4] = 3.0; /* north_ms, on a wing */
            CHECK(fsim_activity_update(world, acts[0], full, 6, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "not_supported") == 0); /* ABI 1.7: a field it has nothing for */
            {
                /* ABI 1.6: what the answer was about - the field, and the limit its value broke */
                fsim_command_detail d;
                double wild[6];
                CHECK(cr.reserved == 5); /* north_ms, the fifth field */
                fsim_command_detail_init(&d);
                CHECK(d.struct_size == sizeof d && d.index == -1 && isnan(d.from));
                CHECK(fsim_last_command_detail(world, &d) == FSIM_OK && d.index == 4 && d.constraint == 0);
                CHECK(strcmp(fsim_reason_name(d.reason), "not_supported") == 0);
                wild[0] = 4.0; wild[1] = 0.0; wild[2] = fsim_hold(); wild[3] = 0.785; wild[4] = fsim_hold(); wild[5] = fsim_hold();
                fsim_command_options_init(&co);
                co.range = FSIM_RANGE_REJECT;
                CHECK(fsim_vehicle_submit(world, b, FSIM_LEVEL_ATTITUDE, wild, 6, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
                CHECK(fsim_last_command_detail(world, &d) == FSIM_OK && d.index == 0 && cr.reserved == 1);
                CHECK(strcmp(fsim_constraint_name(d.constraint), "max_orientation") == 0);
                CHECK(strcmp(fsim_constraint_name(99), "?") == 0);
                d.struct_size = 2; /* too small to fill */
                CHECK(fsim_last_command_detail(world, &d) != FSIM_OK);
            }
        }

        /* an operator's override: the policy's activity ends preempted, a policy command is refused */
        co.source = FSIM_SOURCE_OVERRIDE;
        CHECK(fsim_vehicle_submit(world, a, FSIM_LEVEL_VELOCITY, climb, 4, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
        operator_id = cr.activity;
        CHECK(fsim_activity_get(world, acts[0], &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_CANCELED && ai.by == operator_id);
        CHECK(strcmp(fsim_reason_name(ai.reason), "preempted") == 0);
        CHECK(fsim_activity_update(world, acts[0], cruise, 4, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
        CHECK(strcmp(fsim_reason_name(cr.reason), "activity_ended") == 0);
        CHECK(fsim_vehicle_command_attitude(world, a, &att) != FSIM_OK);
        CHECK(strstr(fsim_last_error(), "authority_held") != NULL);
        CHECK(fsim_activity_update_batch(world, acts, 2, rows, 0) != FSIM_OK); /* acts[0] has ended */
        CHECK(fsim_activity_cancel(world, operator_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        CHECK(fsim_vehicle_activity_count(world, a) >= 2);
        CHECK(fsim_vehicle_activity(world, a, 0, &ai) == FSIM_OK && ai.vehicle == a);
        CHECK(fsim_activity_get(world, ((fsim_activity_id)a << 32) | 999u, &ai) != FSIM_OK);
        CHECK(fsim_vehicle_command_attitude(world, a, &att) == FSIM_OK); /* nothing holds its axes now */
        {
            /* support effectors: flaps set beside the flight activity; no speedbrake on a c172x */
            double position = 0.4, two[2] = {0.4, 0.4};
            fsim_activity_id flaps_id;
            fsim_command_options_init(&co);
            CHECK(fsim_vehicle_submit_support(world, a, FSIM_SUPPORT_FLAPS, &position, 1, &co, &cr) == FSIM_OK);
            CHECK(cr.status == FSIM_COMMAND_ACCEPTED);
            flaps_id = cr.activity;
            CHECK(fsim_vehicle_submit_support(world, a, FSIM_SUPPORT_FLAPS, two, 2, &co, &cr) != FSIM_OK); /* malformed */
            position = 0.2;
            CHECK(fsim_activity_update(world, flaps_id, &position, 1, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_update(world, flaps_id, two, 2, &cr) != FSIM_OK); /* flaps take one field */
            CHECK(fsim_vehicle_submit_support(world, a, FSIM_SUPPORT_SPEEDBRAKE, &position, 1, &co, &cr) == FSIM_OK);
            CHECK(cr.status == FSIM_COMMAND_REJECTED && strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0); /* a stock c172x: declares nothing */
            CHECK(fsim_activity_cancel(world, flaps_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* axes owned apart: an autopilot's height and speed beside a policy's bank */
            double hold[4], bank[6];
            fsim_activity_id held;
            int32_t mode = -1, reason = -1;
            hold[0] = 55.0; hold[1] = 0.0; hold[2] = fsim_hold(); hold[3] = fsim_hold();
            bank[0] = 0.3; bank[1] = fsim_hold(); bank[2] = fsim_hold(); bank[3] = 0.785; bank[4] = fsim_hold(); bank[5] = fsim_hold();
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_AUTOPILOT;
            co.axes = 2u | 8u; /* pitch, thrust */
            CHECK(fsim_vehicle_submit(world, b, FSIM_LEVEL_VELOCITY, hold, 4, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            held = cr.activity;
            co.source = FSIM_SOURCE_POLICY;
            co.axes = 1u; /* roll: yaw goes with it above the actuators */
            CHECK(fsim_vehicle_submit(world, b, FSIM_LEVEL_ATTITUDE, bank, 6, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get(world, cr.activity, &ai) == FSIM_OK && ai.axes == (1u | 4u));
            CHECK(fsim_activity_get(world, held, &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_PENDING); /* not preempted */
            co.axes = 16u; /* flaps alone: no primary axis to fly */
            CHECK(fsim_vehicle_submit(world, b, FSIM_LEVEL_ATTITUDE, bank, 6, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "invalid_axes") == 0);
            /* the vehicle default */
            CHECK(fsim_vehicle_get_default(world, a, &mode) == FSIM_OK && mode == FSIM_DEFAULT_NEUTRAL);
            CHECK(fsim_vehicle_set_default(world, a, FSIM_DEFAULT_HOLD, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_get_default(world, a, &mode) == FSIM_OK && mode == FSIM_DEFAULT_HOLD);
            CHECK(fsim_vehicle_set_default(world, a, 7, &reason) != FSIM_OK);
            CHECK(fsim_vehicle_set_default(world, 999, FSIM_DEFAULT_HOLD, &reason) != FSIM_OK);
            CHECK(strcmp(fsim_reason_name(reason), "unknown_vehicle") == 0);
            CHECK(fsim_vehicle_get_default(world, 999, &mode) != FSIM_OK);
            CHECK(fsim_world_step(world, 1) == FSIM_OK);
            CHECK(fsim_activity_get(world, held, &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_ACTIVE);
        }
        {
            /* the engines' throttles, one per engine, where there is more than one */
            uint32_t twin = 0;
            double throttles[2] = {0.9, 0.4}, five[5] = {0.5, 0.5, 0.5, 0.5, 0.5}, value = -1.0;
            fsim_activity_id engines;
            int32_t protection = -1;
            fsim_envelope_status envelope;
            spec.name = "cap-twin";
            spec.type = "jsbsim:a10c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 140.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &twin) == FSIM_OK);
            fsim_command_options_init(&co);
            CHECK(fsim_vehicle_submit_support(world, twin, FSIM_SUPPORT_ENGINES, throttles, 2, &co, &cr) == FSIM_OK);
            CHECK(cr.status == FSIM_COMMAND_ACCEPTED);
            engines = cr.activity;
            CHECK(fsim_world_step(world, 1) == FSIM_OK);
            throttles[0] = 0.7;
            throttles[1] = fsim_hold(); /* keeps what it flew: 0.4 */
            CHECK(fsim_activity_update(world, engines, throttles, 2, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_vehicle_submit_support(world, twin, FSIM_SUPPORT_ENGINES, five, 5, &co, &cr) != FSIM_OK); /* at most 4 */
            CHECK(fsim_vehicle_submit_support(world, a, FSIM_SUPPORT_ENGINES, throttles, 2, &co, &cr) == FSIM_OK);
            CHECK(cr.status == FSIM_COMMAND_REJECTED && strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0); /* its profile says nothing of its engines */
            CHECK(fsim_world_step(world, 1) == FSIM_OK);
            CHECK(fsim_vehicle_get_property(world, twin, "fcs/throttle-cmd-norm[0]", &value) == FSIM_OK && value == 0.7);
            CHECK(fsim_vehicle_get_property(world, twin, "fcs/throttle-cmd-norm[1]", &value) == FSIM_OK && value == 0.4);
            /* envelope protection: on for a design with an envelope, off for a stock aircraft */
            CHECK(fsim_vehicle_get_protection(world, twin, &protection) == FSIM_OK && protection == FSIM_PROTECTION_LIMIT);
            CHECK(fsim_vehicle_get_protection(world, a, &protection) == FSIM_OK && protection == FSIM_PROTECTION_OFF);
            CHECK(fsim_vehicle_set_protection(world, twin, FSIM_PROTECTION_REPORT) == FSIM_OK);
            CHECK(fsim_vehicle_set_protection(world, twin, 9) != FSIM_OK);
            CHECK(fsim_vehicle_set_protection(world, 999, FSIM_PROTECTION_OFF) != FSIM_OK);
            CHECK(fsim_world_step(world, 1) == FSIM_OK);
            CHECK(fsim_vehicle_envelope(world, twin, &envelope) == FSIM_OK && envelope.mode == FSIM_PROTECTION_REPORT);
            CHECK(envelope.exceeded_updates[2] == 0 && envelope.worst_excess[2] == 0.0); /* level flight: well inside */
            CHECK(fsim_vehicle_envelope(world, 999, &envelope) != FSIM_OK);
            CHECK(strcmp(fsim_limit_name(2), "alpha_max") == 0 && strcmp(fsim_limit_name(FSIM_LIMIT_COUNT), "?") == 0);
        }
        {
            /* ABI 1.6: a route's progress, the commanded state, the A-GRA types */
            fsim_behavior_command route;
            fsim_position_command points[2];
            fsim_activity_progress progress;
            fsim_commanded_state commanded;
            const fsim_vehicle_state* s = fsim_vehicle_state_ptr(world, b);
            uint32_t k, formation = 0;
            memset(&route, 0, sizeof route);
            memset(points, 0, sizeof points);
            points[0].latitude_rad = s->latitude_rad + 0.0005;
            points[0].longitude_rad = s->longitude_rad;
            points[0].altitude_msl_m = 1500.0;
            points[0].airspeed_ms = fsim_hold();
            points[0].capture_radius_m = 300.0;
            points[1] = points[0];
            points[1].latitude_rad += 0.0005;
            route.id = "waypoints";
            route.points = points;
            route.point_count = 2;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE; /* an autopilot holds b's height and speed (above) */
            CHECK(fsim_vehicle_submit_behavior(world, b, &route, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 5) == FSIM_OK);
            fsim_activity_progress_init(&progress);
            CHECK(progress.struct_size == sizeof progress && isnan(progress.percent));
            CHECK(fsim_activity_get_progress(world, cr.activity, &progress) == FSIM_OK);
            CHECK(progress.segment == 0 && progress.segments == 2);
            CHECK(progress.percent >= 0.0 && progress.percent < 100.0 && progress.distance_to_go_m > 1000.0);
            CHECK(progress.altitude_msl_m == 1500.0 && progress.speed_reference == 0.0);
            CHECK(fsim_activity_get_progress(world, ((fsim_activity_id)b << 32) | 999u, &progress) != FSIM_OK);
            fsim_commanded_state_init(&commanded);
            CHECK(fsim_vehicle_commanded(world, b, &commanded) == FSIM_OK);
            CHECK(commanded.top_level == FSIM_LEVEL_BEHAVIOR && commanded.altitude_msl_m == 1500.0 && !isnan(commanded.heading_rad));
            CHECK(fsim_vehicle_commanded(world, 999, &commanded) != FSIM_OK);
            for (k = 0; k < ncap; ++k)
                if (fsim_vehicle_capability(world, b, k, &ci) == FSIM_OK && strcmp(ci.id, "fsim.guidance.formation") == 0) formation = k;
            CHECK(fsim_vehicle_capability_flight_mode(world, b, formation) == FSIM_FLIGHT_MODE_FORMATION);
            CHECK(fsim_vehicle_capability_flight_mode(world, b, attitude) == FSIM_FLIGHT_MODE_NONE);
            CHECK(fsim_vehicle_capability_flight_mode(world, b, 9999) == -1);
            CHECK(strcmp(fsim_flight_mode_name(FSIM_FLIGHT_MODE_HSA_CSA), "hsa_csa") == 0);
            CHECK(strcmp(fsim_flight_mode_name(-1), "?") == 0);
            CHECK(strcmp(fsim_reason_name(21), "invalid_waypoint") == 0);
        }
        {
            /* ABI 1.6: the HSA/CSA mode - a fixed-size setpoint in fields, a partial UPDATE keeping the rest */
            double hsa[6], alt[6], bad[5];
            fsim_activity_progress progress;
            fsim_activity_id mode_id;
            CHECK(fsim_mode_field_count(FSIM_MODE_HSA) == 8 && fsim_mode_field_count(99) == 0); /* (1.15: six leave the optimisation out; 1.20: seven the direction reference) */
            hsa[0] = 3.0; hsa[1] = fsim_hold(); hsa[2] = 50.0; hsa[3] = FSIM_SPEED_TRUE_AIRSPEED; hsa[4] = 1600.0; hsa[5] = FSIM_ALTITUDE_MSL;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE; /* b's autopilot holds its height (above) */
            CHECK(fsim_vehicle_submit_mode(world, b, FSIM_MODE_HSA, hsa, 6, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            mode_id = cr.activity;
            CHECK(fsim_vehicle_submit_mode(world, b, FSIM_MODE_HSA, bad, 5, &co, &cr) != FSIM_OK); /* malformed: 6 fields */
            alt[0] = alt[1] = alt[2] = alt[3] = alt[5] = fsim_hold();
            alt[4] = 1700.0;
            CHECK(fsim_activity_update(world, mode_id, alt, 6, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_update(world, mode_id, alt, 4, &cr) != FSIM_OK); /* malformed */
            CHECK(fsim_world_step(world, 1) == FSIM_OK);
            fsim_activity_progress_init(&progress);
            CHECK(fsim_activity_get_progress(world, mode_id, &progress) == FSIM_OK);
            CHECK(progress.altitude_msl_m == 1700.0 && progress.speed_ms == 50.0 && fabs(progress.heading_rad - 3.0) < 1e-9);
            alt[4] = fsim_hold();
            alt[3] = FSIM_SPEED_MACH; /* a reference without its value: an UPDATE has nothing to take it from */
            CHECK(fsim_activity_update(world, mode_id, alt, 6, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "invalid_parameter") == 0 && cr.reserved == 3);
            CHECK(fsim_activity_cancel(world, mode_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.6: a route - its options in fields, its waypoints beside them; an UPDATE with new ones or none */
            double options[4], later[4];
            fsim_waypoint way[3];
            double older[3 * (offsetof(fsim_waypoint, id) / sizeof(double))]; /* an older header's waypoints: no id */
            fsim_activity_progress progress;
            fsim_command_detail detail;
            fsim_activity_id route_id;
            const fsim_vehicle_state* s = fsim_vehicle_state_ptr(world, b);
            int i;
            CHECK(fsim_mode_field_count(FSIM_MODE_ROUTE) == 4);
            options[0] = FSIM_PROJECTION_GREAT_CIRCLE; options[1] = 0.0; options[2] = FSIM_END_CONTINUE; options[3] = 0.0;
            for (i = 0; i < 3; ++i) {
                fsim_waypoint_init(&way[i]);
                way[i].latitude_rad = s->latitude_rad + 0.00035 * (i + 1); /* 2.2 km apart, north */
                way[i].longitude_rad = s->longitude_rad + (i == 1 ? 0.0005 : 0.0);
                way[i].id = 7 + (uint64_t)i;
            }
            CHECK(way[0].struct_size == sizeof way[0] && isnan(way[0].speed) && way[0].turn == FSIM_TURN_FLY_BY);
            way[0].altitude_m = 1550.0;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE; /* b's autopilot holds its height (above) */
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, way, 3, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            CHECK(fsim_vehicle_submit_route(world, b, options, 3, way, 3, &co, &cr) != FSIM_OK); /* malformed: 4 fields */
            CHECK(fsim_world_step(world, 2) == FSIM_OK);
            fsim_activity_progress_init(&progress);
            CHECK(fsim_activity_get_progress(world, route_id, &progress) == FSIM_OK);
            CHECK(progress.segment == 0 && progress.segments == 3 && progress.segment_id == 7 && progress.altitude_msl_m < 1550.0);
            /* a waypoint it cannot fly: refused, naming it; its reserved is the index + 1 */
            way[2].latitude_rad = NAN;
            CHECK(fsim_activity_update_route(world, route_id, options, 4, way, 3, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 3);
            fsim_command_detail_init(&detail);
            CHECK(fsim_last_command_detail(world, &detail) == FSIM_OK && detail.index == 2);
            /* new waypoints laid out by an older header, its struct_size apart (without the id): the rest as fsim_waypoint_init leaves it */
            way[2].latitude_rad = s->latitude_rad + 0.00105;
            for (i = 0; i < 3; ++i) {
                way[i].struct_size = (uint32_t)offsetof(fsim_waypoint, id);
                memcpy((char*)older + (size_t)i * offsetof(fsim_waypoint, id), &way[i], offsetof(fsim_waypoint, id));
            }
            CHECK(fsim_activity_update_route(world, route_id, options, 4, (const fsim_waypoint*)(const void*)older, 3, &cr) == FSIM_OK &&
                  cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 1) == FSIM_OK && fsim_activity_get_progress(world, route_id, &progress) == FSIM_OK);
            CHECK(progress.segment_id == 0); /* (the ids were beyond the size given) */
            /* its options alone keep its waypoints: flown again from the point it starts at */
            later[0] = later[1] = later[2] = fsim_hold(); later[3] = 2.0;
            CHECK(fsim_activity_update(world, route_id, later, 4, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 1) == FSIM_OK && fsim_activity_get_progress(world, route_id, &progress) == FSIM_OK);
            CHECK(progress.segment == 2 && progress.segments == 3);
            /* a route through the modes' call has no waypoints */
            CHECK(fsim_vehicle_submit_mode(world, b, FSIM_MODE_ROUTE, options, 4, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 1);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.6: a loiter pattern - twelve fields, fsim_hold() taking the defaults (an orbit here), an UPDATE merging */
            double pattern[12], wider[12];
            fsim_activity_progress progress;
            fsim_activity_id orbit_id;
            int k;
            CHECK(fsim_mode_field_count(FSIM_MODE_PATTERN) == 35); /* (1.15: twelve leave the optimisation out; 1.21 to 1.23: its shape's after) */
            for (k = 0; k < 12; ++k) pattern[k] = wider[k] = fsim_hold();
            pattern[0] = FSIM_PATTERN_ORBIT;
            pattern[5] = 800.0; /* radius_m */
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE; /* b's autopilot holds its height (above) */
            CHECK(fsim_vehicle_submit_mode(world, b, FSIM_MODE_PATTERN, pattern, 12, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            orbit_id = cr.activity;
            CHECK(fsim_vehicle_submit_mode(world, b, FSIM_MODE_PATTERN, pattern, 11, &co, &cr) != FSIM_OK); /* malformed: 12 fields */
            fsim_activity_progress_init(&progress);
            CHECK(fsim_world_step(world, 2) == FSIM_OK && fsim_activity_get_progress(world, orbit_id, &progress) == FSIM_OK);
            CHECK(progress.segments == 1 && progress.segment == 0 && progress.speed_ms > 20.0); /* the airspeed it flies */
            wider[5] = 1200.0; /* only the radius */
            CHECK(fsim_activity_update(world, orbit_id, wider, 12, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            wider[5] = fsim_hold();
            wider[6] = 0.5; /* clockwise: 0 or 1 */
            CHECK(fsim_activity_update(world, orbit_id, wider, 12, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED && cr.reserved == 7);
            CHECK(fsim_activity_cancel(world, orbit_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.6: a curve - its options in fields, its Bezier segments beside them; appended to by UPDATE */
            double fields[8], later[8];
            fsim_bezier_segment seg[2], more, hairpin;
            fsim_activity_progress progress;
            fsim_command_detail detail;
            fsim_activity_id curve_id;
            int k;
            CHECK(fsim_mode_field_count(FSIM_MODE_CURVE) == 20); /* (eight still taken: 1.25's after them) */
            for (k = 0; k < 8; ++k) fields[k] = later[k] = fsim_hold();
            fsim_bezier_segment_init(&seg[0]);
            fsim_bezier_segment_init(&seg[1]);
            fsim_bezier_segment_init(&more);
            fsim_bezier_segment_init(&hairpin);
            CHECK(seg[0].struct_size == sizeof seg[0] && seg[0].north[3] == 0.0 && seg[0].down[5] == 0.0);
            for (k = 0; k < 6; ++k) { /* north, 2 km a segment, from where the aircraft is (the reference, left out) */
                seg[0].north[k] = 400.0 * k;
                seg[1].north[k] = 2000.0 + 400.0 * k;
                more.north[k] = 4000.0 + 400.0 * k;
            }
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE; /* b's autopilot holds its height (above) */
            CHECK(fsim_vehicle_submit_curve(world, b, fields, 8, seg, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            curve_id = cr.activity;
            CHECK(fsim_vehicle_submit_curve(world, b, fields, 7, seg, 2, &co, &cr) != FSIM_OK); /* malformed: 8 fields */
            fsim_activity_progress_init(&progress);
            CHECK(fsim_world_step(world, 2) == FSIM_OK && fsim_activity_get_progress(world, curve_id, &progress) == FSIM_OK);
            CHECK(progress.segment == 0 && progress.segments == 2 && progress.distance_to_go_m > 3000.0);
            /* appended after its end, from the same reference */
            later[7] = 1.0; /* append */
            CHECK(fsim_activity_update_curve(world, curve_id, later, 8, &more, 1, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 1) == FSIM_OK && fsim_activity_get_progress(world, curve_id, &progress) == FSIM_OK);
            CHECK(progress.segments == 3);
            /* where the curve does not end: refused, naming the segment (reserved: its index + 1) */
            more.north[0] += 5.0;
            CHECK(fsim_activity_update_curve(world, curve_id, later, 8, &more, 1, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "invalid_curve") == 0 && cr.reserved == 1);
            /* a hairpin tighter than it can turn: the segment, and the section of it */
            for (k = 0; k < 6; ++k) {
                hairpin.north[k] = k < 3 ? 30.0 * k : 30.0 * (5 - k);
                hairpin.east[k] = k < 3 ? 0.0 : 20.0;
            }
            CHECK(fsim_vehicle_submit_curve(world, b, fields, 8, &hairpin, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            fsim_command_detail_init(&detail);
            CHECK(fsim_last_command_detail(world, &detail) == FSIM_OK && detail.index == 0);
            CHECK(strcmp(fsim_constraint_name(detail.constraint), "max_turn_rate") == 0);
            CHECK(detail.from > 0.0 && detail.from < detail.to && detail.to < 1.0);
            /* its options alone: how it is flown, not where */
            later[7] = fsim_hold();
            later[4] = 50.0; /* speed_max_ms */
            CHECK(fsim_activity_update(world, curve_id, later, 8, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 1) == FSIM_OK && fsim_activity_get_progress(world, curve_id, &progress) == FSIM_OK);
            CHECK(progress.segments == 3);
            CHECK(fsim_activity_cancel(world, curve_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.24: a curve's segments as A-GRA's schema gives them - a clamped rational cubic, read back as given;
               appended; one not clamped refused naming it; in a batch, its own kind */
            double fields[8], later[8];
            fsim_nurbs_segment s, t, bad;
            fsim_batch_command sp, item;
            fsim_command_result results[1];
            fsim_activity_id nurbs_id;
            int k;
            const double north[7] = {0.0, 1200.0, 2400.0, 4000.0, 5600.0, 6800.0, 8000.0}, east[7] = {0.0, 0.0, 400.0, 400.0, -400.0, 0.0, 0.0};
            const double weights[7] = {1.0, 1.4, 0.8, 1.0, 1.25, 0.9, 1.0}, knots[11] = {0.0, 0.0, 0.0, 0.0, 0.2, 0.45, 0.7, 1.0, 1.0, 1.0, 1.0};
            for (k = 0; k < 8; ++k) fields[k] = later[k] = fsim_hold();
            fsim_nurbs_segment_init(&s);
            CHECK(s.struct_size == sizeof s && s.weight[9] == 1.0 && isnan(s.curvature) && isnan(s.first_index) && s.points == 0);
            s.points = 7, s.knots = 11;
            for (k = 0; k < 7; ++k) s.north[k] = north[k], s.east[k] = east[k], s.weight[k] = weights[k];
            for (k = 0; k < 11; ++k) s.knot[k] = knots[k];
            t = s;
            for (k = 0; k < 7; ++k) t.north[k] += 8000.0; /* (from where s ends) */
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_nurbs(world, b, fields, 8, &s, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            nurbs_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, nurbs_id, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_NURBS && sp.segment_count == 1 && sp.nurbs != NULL &&
                  sp.segments == NULL);
            CHECK(sp.nurbs[0].points == 7 && sp.nurbs[0].knots == 11 && sp.nurbs[0].weight[1] == 1.4 && sp.nurbs[0].knot[5] == 0.45);
            later[7] = 1.0; /* append */
            CHECK(fsim_activity_update_nurbs(world, nurbs_id, later, 8, &t, 1, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, nurbs_id, &sp) == FSIM_OK && sp.segment_count == 2);
            bad = s;
            bad.knot[3] = 0.1; /* not clamped at its start */
            CHECK(fsim_vehicle_submit_nurbs(world, b, fields, 8, &bad, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_curve") == 0 && cr.reserved == 1);
            memset(&item, 0, sizeof item);
            item.struct_size = sizeof item;
            item.kind = FSIM_BATCH_NURBS, item.fields = fields, item.count = 8, item.nurbs = &s, item.segment_count = 1, item.options = &co;
            CHECK(fsim_vehicle_submit_batch(world, b, &item, 1, results, NULL) == FSIM_OK && results[0].status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_cancel(world, results[0].activity, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.25 (4.27): a curve's reference as A-GRA's schema gives it - within an altitude range, its points laid out
               along great circles and read as offsets up, read back; its reference in a frame; a third out of range refused
               naming it; where it is, given with its options alone, refused; in a batch, its shape beside it */
            double fields[21], later[20];
            fsim_nurbs_segment s;
            fsim_batch_command sp, item;
            fsim_command_result results[1];
            fsim_frame_spec frame;
            fsim_activity_id curve_id;
            const fsim_vehicle_state* at;
            uint64_t frame_id = 0;
            int k;
            for (k = 0; k < 21; ++k) fields[k] = fsim_hold();
            for (k = 0; k < 20; ++k) later[k] = fsim_hold();
            fsim_nurbs_segment_init(&s);
            s.points = 4, s.knots = 8;
            for (k = 0; k < 4; ++k) s.north[k] = 2000.0 * k, s.down[k] = 30.0 * k; /* (up, read as offsets up: 90 m by its end) */
            for (k = 0; k < 8; ++k) s.knot[k] = k < 4 ? 0.0 : 1.0;
            at = fsim_vehicle_state_ptr(world, b);
            fields[9] = at->altitude_msl_m - 100.0, fields[10] = at->altitude_msl_m + 100.0; /* its range: the aircraft's altitude within it */
            fields[12] = FSIM_FRAME_GREAT_CIRCLE, fields[13] = FSIM_CURVE_Z_ALTITUDE_OFFSET;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_nurbs(world, b, fields, 20, &s, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            curve_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, curve_id, &sp) == FSIM_OK && sp.count == 20 && sp.fields[9] == fields[9] && sp.fields[10] == fields[10] &&
                  sp.fields[12] == FSIM_FRAME_GREAT_CIRCLE && sp.fields[13] == FSIM_CURVE_Z_ALTITUDE_OFFSET && isnan(sp.fields[14]));
            CHECK(fabs(sp.fields[2] - at->altitude_msl_m) < 1e-6); /* (left out: the aircraft's, within its range) */
            /* where it is changes only with its segments: given with its options alone, refused naming the field */
            later[0] = at->latitude_rad;
            CHECK(fsim_activity_update(world, curve_id, later, 20, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED && cr.reserved == 1);
            later[0] = fsim_hold(), later[12] = FSIM_FRAME_RHUMB;
            CHECK(fsim_activity_update(world, curve_id, later, 20, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED && cr.reserved == 13);
            later[12] = fsim_hold(), later[4] = 60.0; /* how it is flown: taken */
            CHECK(fsim_activity_update(world, curve_id, later, 20, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            /* its reference in a frame: 1 km north of its origin */
            fsim_frame_spec_init(&frame);
            frame.origin = FSIM_FRAME_FIXED;
            frame.latitude_rad = at->latitude_rad, frame.longitude_rad = at->longitude_rad, frame.altitude_msl_m = at->altitude_msl_m;
            CHECK(fsim_world_create_frame(world, &frame, &frame_id) == FSIM_OK && frame_id > 0);
            fields[9] = fields[10] = fsim_hold();
            fields[14] = (double)frame_id, fields[17] = 1000.0;
            CHECK(fsim_vehicle_submit_nurbs(world, b, fields, 20, &s, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.count == 20 && sp.fields[14] == (double)frame_id && sp.fields[17] == 1000.0);
            CHECK(fabs(sp.fields[0] - (at->latitude_rad + 1000.0 / 6378137.0)) < 1e-5); /* (where it is: the frame's point) */
            fields[13] = 3.0; /* a third's reading is 0 to 2 */
            CHECK(fsim_vehicle_submit_nurbs(world, b, fields, 20, &s, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED && cr.reserved == 14);
            CHECK(fsim_vehicle_submit_nurbs(world, b, fields, 21, &s, 1, &co, &cr) != FSIM_OK); /* malformed: 20 at most */
            fields[13] = FSIM_CURVE_Z_ALTITUDE_OFFSET;
            memset(&item, 0, sizeof item);
            item.struct_size = sizeof item;
            item.kind = FSIM_BATCH_NURBS, item.fields = fields, item.count = 20, item.nurbs = &s, item.segment_count = 1, item.options = &co;
            CHECK(fsim_vehicle_submit_batch(world, b, &item, 1, results, NULL) == FSIM_OK && results[0].status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, results[0].activity, &sp) == FSIM_OK && sp.count == 20 && sp.fields[14] == (double)frame_id);
            CHECK(fsim_activity_cancel(world, results[0].activity, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.26 (4.29): a route's waypoints as A-GRA's schema gives them - a block, a waypoint's type, a point in a
               frame - read back; a type not built refused, naming its point */
            fsim_waypoint pts[2];
            fsim_batch_command sp;
            fsim_frame_spec frame;
            uint64_t frame_id = 0;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            int k;
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, b);
            fsim_waypoint_init(&pts[0]);
            fsim_waypoint_init(&pts[1]);
            CHECK(pts[0].struct_size == sizeof pts[0] && isnan(pts[0].altitude_min_m) && isnan(pts[0].kind) && isnan(pts[0].waypoint_type) &&
                  isnan(pts[0].frame) && isnan(pts[0].frame_z_m));
            pts[0].latitude_rad = at->latitude_rad + 0.02, pts[0].longitude_rad = at->longitude_rad;
            pts[0].altitude_min_m = at->altitude_msl_m + 100.0, pts[0].altitude_max_m = at->altitude_msl_m + 300.0; /* (its altitude left out) */
            pts[0].waypoint_type = FSIM_WAYPOINT_PASSIVE;                                                      /* (given alone: a waypoint) */
            fsim_frame_spec_init(&frame);
            frame.latitude_rad = at->latitude_rad + 0.04, frame.longitude_rad = at->longitude_rad;
            CHECK(fsim_world_create_frame(world, &frame, &frame_id) == FSIM_OK && frame_id > 0);
            pts[1].frame = (double)frame_id, pts[1].frame_y_m = 1000.0; /* (1 km east of its origin) */
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_ROUTE && sp.waypoint_count == 2);
            CHECK(sp.waypoints[0].altitude_m == pts[0].altitude_min_m && sp.waypoints[0].altitude_max_m == pts[0].altitude_max_m);
            CHECK(sp.waypoints[0].kind == FSIM_END_POINT_WAYPOINT && sp.waypoints[0].waypoint_type == FSIM_WAYPOINT_PASSIVE);
            CHECK(sp.waypoints[1].frame == (double)frame_id && sp.waypoints[1].frame_y_m == 1000.0);
            CHECK(fabs((sp.waypoints[1].longitude_rad - frame.longitude_rad) * 6371008.8 * cos(frame.latitude_rad) - 1000.0) < 1.0); /* (placed there) */
            pts[0].waypoint_type = FSIM_WAYPOINT_HARD_DITCH; /* (a ditch: FA-16's) */
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0 && cr.reserved == 1);
            pts[0].waypoint_type = FSIM_WAYPOINT_NAV_ONLY, pts[0].kind = FSIM_END_POINT_TURN_POINT; /* (a type is a waypoint's) */
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 1);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.27 (4.30): turn points - an arc from a start turn point to an end turn point, read back; a radius the arc
               does not have refused, naming the point it does not reach */
            fsim_waypoint pts[3];
            fsim_batch_command sp;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            int k;
            const double r = 1500.0;
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, b);
            for (k = 0; k < 3; ++k) fsim_waypoint_init(&pts[k]);
            CHECK(isnan(pts[0].course_rad) && isnan(pts[0].turn_radius_m));
            /* 3 km north of b, a quarter circle of 1.5 km from north round to the right - east - and on east 3 km */
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad;
            pts[0].turn = FSIM_TURN_START_TURN, pts[0].turn_radius_m = r, pts[0].course_rad = 0.0;
            pts[1].latitude_rad = at->latitude_rad + (3000.0 + r) / 6371008.8;
            pts[1].longitude_rad = at->longitude_rad + r / (6371008.8 * cos(at->latitude_rad));
            pts[1].turn = FSIM_TURN_END_TURN;
            pts[2].latitude_rad = pts[1].latitude_rad, pts[2].longitude_rad = pts[1].longitude_rad + 3000.0 / (6371008.8 * cos(at->latitude_rad));
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 3, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.waypoint_count == 3);
            CHECK(sp.waypoints[0].turn == FSIM_TURN_START_TURN && sp.waypoints[0].turn_radius_m == r && sp.waypoints[0].course_rad == 0.0);
            CHECK(sp.waypoints[1].turn == FSIM_TURN_END_TURN && isnan(sp.waypoints[1].course_rad));
            pts[0].turn_radius_m = 2000.0; /* (the arc through the next point is 1.5 km) */
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 3, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 2);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.28 (4.31): a loiter point's loiter - twice round an orbit, its place its point's - read back complete; a
               loiter point with none refused, naming it; an UPDATE with its waypoints and theirs; a radius tighter than it
               flies held to it, named by its point and its field from 100; a batch's route with its loiters */
            fsim_waypoint pts[3];
            fsim_route_loiter lo;
            fsim_batch_command sp, item;
            fsim_command_adjustment adj;
            fsim_command_detail d;
            fsim_command_result answer;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            int k;
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, b);
            for (k = 0; k < 3; ++k) fsim_waypoint_init(&pts[k]);
            fsim_route_loiter_init(&lo);
            CHECK(lo.struct_size == sizeof lo && lo.point == 0 && isnan(lo.fields[0]) && isnan(lo.fields[34]) && isnan(lo.end_time_s));
            CHECK(fsim_mode_field_count(FSIM_MODE_PATTERN) == 35);
            /* 3 km and 8 km north of b - twice round an orbit there - then 3 km east of it */
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad;
            pts[1].latitude_rad = at->latitude_rad + 8000.0 / 6371008.8, pts[1].longitude_rad = at->longitude_rad;
            pts[1].kind = FSIM_END_POINT_LOITER_POINT;
            pts[2].latitude_rad = pts[1].latitude_rad, pts[2].longitude_rad = at->longitude_rad + 3000.0 / (6371008.8 * cos(at->latitude_rad));
            lo.point = 1;
            lo.fields[0] = FSIM_PATTERN_ORBIT;
            lo.fields[13 + 4] = 2.0; /* (its shape's orbits) */
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route_loiters(world, b, options, 4, pts, 3, &lo, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_ROUTE && sp.loiter_count == 1);
            CHECK(sp.loiters[0].point == 1 && sp.loiters[0].fields[0] == FSIM_PATTERN_ORBIT && sp.loiters[0].fields[13 + 4] == 2.0);
            CHECK(isnan(sp.loiters[0].fields[1]) && sp.loiters[0].fields[5] > 100.0 && isnan(sp.loiters[0].end_time_s)); /* (its place its
                                                                                                                           point's; its radius) */
            /* none for its loiter point: refused, naming it */
            CHECK(fsim_vehicle_submit_route_loiters(world, b, options, 4, pts, 3, &lo, 0, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 2);
            /* an UPDATE: its waypoints again, and their loiter once round */
            lo.fields[13 + 4] = 1.0;
            CHECK(fsim_activity_update_route_loiters(world, route_id, FSIM_SOURCE_OVERRIDE, 0, options, 4, pts, 3, &lo, 1, &cr) == FSIM_OK &&
                  cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.loiter_count == 1 && sp.loiters[0].fields[13 + 4] == 1.0);
            /* a radius of 20 m: held to the tightest it flies, named by its point (1) and its field (100 + 5) */
            lo.fields[5] = 20.0;
            CHECK(fsim_vehicle_submit_route_loiters(world, b, options, 4, pts, 3, &lo, 1, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED &&
                  (cr.flags & FSIM_COMMAND_CLAMPED) != 0);
            fsim_command_detail_init(&d);
            CHECK(fsim_last_command_detail(world, &d) == FSIM_OK && d.adjustment_count >= 1);
            fsim_command_adjustment_init(&adj);
            CHECK(fsim_last_command_adjustment(world, 0, &adj) == FSIM_OK && adj.index == 1 && adj.field == 100 + 5 && adj.requested == 20.0);
            route_id = cr.activity;
            /* a batch's route with its loiter (where its struct has them) */
            memset(&item, 0, sizeof item);
            item.struct_size = sizeof item;
            item.kind = FSIM_BATCH_ROUTE, item.code = FSIM_MODE_ROUTE, item.fields = options, item.count = 4;
            item.waypoints = pts, item.waypoint_count = 3, item.options = &co;
            lo.fields[5] = fsim_hold();
            item.loiters = &lo, item.loiter_count = 1;
            CHECK(fsim_vehicle_submit_batch(world, b, &item, 1, &answer, NULL) == FSIM_OK && answer.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, answer.activity, &sp) == FSIM_OK && sp.loiter_count == 1 && sp.loiters[0].point == 1);
            CHECK(fsim_activity_cancel(world, answer.activity, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            (void)route_id;
        }
        {
            /* ABI 1.29 (4.32): a segment's performance - its acceleration read back; the best range speed and a climb
               optimisation on the stock C172x, which has no performance tables, not implemented, naming its point (reserved:
               its index + 1); an acceleration of 0 refused */
            fsim_waypoint pts[2];
            fsim_batch_command sp;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            int k;
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, b);
            for (k = 0; k < 2; ++k) fsim_waypoint_init(&pts[k]);
            CHECK(isnan(pts[0].speed_optimization) && isnan(pts[0].climb_optimization) && isnan(pts[0].acceleration_ms2));
            /* 3 km north of b at 55 m/s, then on to 8 km at 45 m/s, reached at 0.3 m/s^2 */
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad, pts[0].speed = 55.0;
            pts[1].latitude_rad = at->latitude_rad + 8000.0 / 6371008.8, pts[1].longitude_rad = at->longitude_rad;
            pts[1].speed = 45.0, pts[1].acceleration_ms2 = 0.3;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.waypoint_count == 2);
            CHECK(sp.waypoints[1].acceleration_ms2 == 0.3 && sp.waypoints[1].speed == 45.0);
            CHECK(isnan(sp.waypoints[1].speed_optimization) && isnan(sp.waypoints[1].climb_optimization));
            pts[1].speed_optimization = FSIM_SPEED_LONG_RANGE_CRUISE;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0 && cr.reserved == 2);
            pts[1].speed_optimization = fsim_hold(), pts[1].climb_optimization = FSIM_CLIMB_BEST_RATE;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0 && cr.reserved == 2);
            pts[1].climb_optimization = fsim_hold(), pts[1].acceleration_ms2 = 0.0;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 2);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        }
        {
            /* ABI 1.30 (4.33): a required time of arrival - a hangar C172's window read back, its progress estimating its
               arrival in it; the stock C172x's (no performance tables) not implemented, and a window upside down refused,
               each at its point (reserved: its index + 1) */
            fsim_waypoint pts[2];
            fsim_batch_command sp;
            fsim_activity_progress prog;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            uint32_t timed = 0;
            int k;
            const double now = fsim_world_time(world);
            spec.name = "cap-arrival";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &timed) == FSIM_OK);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, timed);
            for (k = 0; k < 2; ++k) fsim_waypoint_init(&pts[k]);
            CHECK(isnan(pts[0].arrival_begin_s) && isnan(pts[0].arrival_end_s));
            /* 3 km north at 50 m/s, then 5 km on: there between 200 and 210 s from now (it would be at 160 s: slowed) */
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad, pts[0].speed = 50.0;
            pts[1].latitude_rad = at->latitude_rad + 8000.0 / 6371008.8, pts[1].longitude_rad = at->longitude_rad;
            pts[1].arrival_begin_s = now + 200.0, pts[1].arrival_end_s = now + 210.0;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route(world, timed, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.waypoint_count == 2);
            CHECK(sp.waypoints[1].arrival_begin_s == now + 200.0 && sp.waypoints[1].arrival_end_s == now + 210.0);
            CHECK(fsim_world_step(world, 30) == FSIM_OK);
            fsim_activity_progress_init(&prog);
            CHECK(isnan(prog.arrival_s) && isnan(prog.arrival_delta_s));
            CHECK(fsim_activity_get_progress(world, route_id, &prog) == FSIM_OK);
            CHECK(fabs(prog.arrival_s - (now + 202.5)) < 1e-6 && prog.arrival_delta_s == 0.0); /* (aimed a quarter of it inside) */
            CHECK(prog.speed_reference == FSIM_SPEED_GROUND_SPEED && prog.speed_ms < 50.0);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            /* the stock C172x's: not implemented; upside down: invalid */
            at = fsim_vehicle_state_ptr(world, b);
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad;
            pts[1].latitude_rad = at->latitude_rad + 8000.0 / 6371008.8, pts[1].longitude_rad = at->longitude_rad;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0 && cr.reserved == 2);
            pts[1].arrival_begin_s = now + 300.0;
            CHECK(fsim_vehicle_submit_route(world, b, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 2);
        }
        {
            /* ABI 1.31 (4.34): planned states - a hangar C172's through a state's altitude at its time, read back (its
               altitude reference completed, what else it gives kept), its progress estimating its arrival there; one off
               its leg refused at its point (reserved: its index + 1), in a batch too; a time on the stock C172x (no
               performance tables) not implemented; an UPDATE's new waypoints with theirs */
            fsim_waypoint pts[2];
            fsim_route_state st[2];
            fsim_batch_command sp, item;
            fsim_command_result answer;
            fsim_activity_progress prog;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            uint32_t planned = 0;
            int k;
            const double now = fsim_world_time(world);
            spec.name = "cap-states";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &planned) == FSIM_OK);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, planned);
            for (k = 0; k < 2; ++k) fsim_waypoint_init(&pts[k]), fsim_route_state_init(&st[k]);
            CHECK(st[0].struct_size == sizeof st[0] && isnan(st[0].fields[0]) && isnan(st[0].fields[28]));
            /* 3 km north at 50 m/s, then 5 km on at 1500 m; 5.5 km north, 1550 m at 140 s from now (it would be there at 110 s:
               slowed), and before it, 1.5 km north, a yaw alone */
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad, pts[0].speed = 50.0;
            pts[0].altitude_m = 1500.0;
            pts[1].latitude_rad = at->latitude_rad + 8000.0 / 6371008.8, pts[1].longitude_rad = at->longitude_rad, pts[1].altitude_m = 1500.0;
            st[0].point = 0, st[0].fields[0] = at->latitude_rad + 1500.0 / 6371008.8, st[0].fields[1] = at->longitude_rad, st[0].fields[23] = 0.0;
            st[1].point = 1, st[1].fields[0] = at->latitude_rad + 5500.0 / 6371008.8, st[1].fields[1] = at->longitude_rad;
            st[1].fields[2] = 1550.0, st[1].fields[4] = now + 140.0;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route_states(world, planned, options, 4, pts, 2, NULL, 0, st, 2, &co, &cr) == FSIM_OK &&
                  cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.state_count == 2);
            CHECK(sp.states[0].fields[23] == 0.0 && isnan(sp.states[0].fields[4]));
            CHECK(sp.states[1].point == 1 && sp.states[1].fields[2] == 1550.0 && sp.states[1].fields[4] == now + 140.0);
            CHECK(sp.states[1].fields[3] == sp.waypoints[1].altitude_reference); /* (completed: its point's) */
            CHECK(fsim_world_step(world, 30) == FSIM_OK);
            fsim_activity_progress_init(&prog);
            CHECK(fsim_activity_get_progress(world, route_id, &prog) == FSIM_OK);
            CHECK(fabs(prog.arrival_s - (now + 140.0)) < 1e-6 && prog.arrival_delta_s == 0.0); /* (at its time) */
            CHECK(prog.speed_reference == FSIM_SPEED_GROUND_SPEED && prog.speed_ms < 50.0);
            /* an UPDATE's new waypoints with theirs: none */
            CHECK(fsim_activity_update_route_states(world, route_id, FSIM_SOURCE_OVERRIDE, 0, options, 4, pts, 2, NULL, 0, NULL, 0, &cr) == FSIM_OK &&
                  cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.state_count == 0);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            /* one off its leg (a kilometre east): invalid, at its point; in a batch too */
            at = fsim_vehicle_state_ptr(world, planned);
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad;
            pts[1].latitude_rad = at->latitude_rad + 8000.0 / 6371008.8, pts[1].longitude_rad = at->longitude_rad;
            st[1].fields[0] = at->latitude_rad + 5500.0 / 6371008.8, st[1].fields[1] = at->longitude_rad + 1000.0 / (6371008.8 * cos(at->latitude_rad));
            st[1].fields[4] = fsim_hold();
            CHECK(fsim_vehicle_submit_route_states(world, planned, options, 4, pts, 2, NULL, 0, &st[1], 1, &co, &cr) == FSIM_OK &&
                  cr.status == FSIM_COMMAND_REJECTED && strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 2);
            memset(&item, 0, sizeof item);
            item.struct_size = sizeof item;
            item.kind = FSIM_BATCH_ROUTE, item.code = FSIM_MODE_ROUTE, item.fields = options, item.count = 4;
            item.waypoints = pts, item.waypoint_count = 2, item.options = &co;
            item.states = &st[1], item.state_count = 1;
            CHECK(fsim_vehicle_submit_batch(world, planned, &item, 1, &answer, NULL) == FSIM_OK && answer.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(answer.reason), "invalid_waypoint") == 0 && answer.reserved == 2);
            /* the stock C172x's time: not implemented */
            at = fsim_vehicle_state_ptr(world, b);
            pts[0].latitude_rad = at->latitude_rad + 3000.0 / 6371008.8, pts[0].longitude_rad = at->longitude_rad;
            pts[1].latitude_rad = at->latitude_rad + 8000.0 / 6371008.8, pts[1].longitude_rad = at->longitude_rad;
            st[1].fields[0] = at->latitude_rad + 5500.0 / 6371008.8, st[1].fields[1] = at->longitude_rad, st[1].fields[4] = now + 300.0;
            CHECK(fsim_vehicle_submit_route_states(world, b, options, 4, pts, 2, NULL, 0, &st[1], 1, &co, &cr) == FSIM_OK &&
                  cr.status == FSIM_COMMAND_REJECTED && strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0 && cr.reserved == 2);
        }
        {
            /* ABI 1.32 (4.35): a required navigation performance - read back; a hangar C172 turning onto a leg 3 km to its
               right, 20 m off it and more, its activity's constraints saying so (32), and remembering it; one of 0 refused at
               its point (reserved: its index + 1) */
            fsim_waypoint pts[2];
            fsim_batch_command sp;
            fsim_activity_info info;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            uint32_t monitored = 0;
            double yaw, north, east;
            int k;
            spec.name = "cap-rnp";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &monitored) == FSIM_OK);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, monitored);
            yaw = at->euler_rad[2], north = -sin(yaw), east = cos(yaw); /* (its right) */
            for (k = 0; k < 2; ++k) {
                fsim_waypoint_init(&pts[k]);
                pts[k].latitude_rad = at->latitude_rad + (k + 1) * 3000.0 * north / 6371008.8;
                pts[k].longitude_rad = at->longitude_rad + (k + 1) * 3000.0 * east / (6371008.8 * cos(at->latitude_rad));
                pts[k].rnp_m = 20.0;
            }
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route(world, monitored, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.waypoint_count == 2 && sp.waypoints[0].rnp_m == 20.0);
            CHECK(fsim_world_step(world, 150) == FSIM_OK);
            CHECK(fsim_activity_get(world, route_id, &info) == FSIM_OK);
            CHECK((info.constraints & 32u) != 0 && (info.constraints_seen & 32u) != 0);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            pts[1].rnp_m = 0.0;
            CHECK(fsim_vehicle_submit_route(world, monitored, options, 4, pts, 2, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 2);
            fsim_waypoint_init(&pts[0]);
            CHECK(isnan(pts[0].rnp_m));
        }
        {
            /* ABI 1.40 (4.43): a must fly into a zone - a polygon with a hole kept and read back; an ellipse given with a must
               fly, entered; a malformed one refused naming its field from 10 */
            fsim_op_zone zone, back;
            fsim_zone_vertex square[4], hole[3];
            const fsim_zone_vertex* holes[1];
            uint32_t hole_sizes[1] = {3};
            fsim_command_result zr;
            fsim_activity_info zi;
            const fsim_vehicle_state* at;
            double zfields[10];
            uint32_t zoned = 0;
            int32_t reason = -1;
            int k;
            const double sq[4][2] = {{1000.0, 3000.0}, {3000.0, 3000.0}, {3000.0, 5000.0}, {1000.0, 5000.0}};
            const double ho[3][2] = {{1500.0, 3500.0}, {2500.0, 3500.0}, {2000.0, 4500.0}};
            spec.name = "must-fly-zone";
            spec.type = "jsbsim:c172x";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &zoned) == FSIM_OK);
            at = fsim_vehicle_state_ptr(world, zoned);
            for (k = 0; k < 4; ++k) {
                square[k].latitude_rad = at->latitude_rad + sq[k][0] / 6371000.0;
                square[k].longitude_rad = at->longitude_rad + sq[k][1] / (6371000.0 * cos(at->latitude_rad));
                square[k].x_m = square[k].y_m = fsim_hold();
            }
            for (k = 0; k < 3; ++k) {
                hole[k].latitude_rad = at->latitude_rad + ho[k][0] / 6371000.0;
                hole[k].longitude_rad = at->longitude_rad + ho[k][1] / (6371000.0 * cos(at->latitude_rad));
                hole[k].x_m = hole[k].y_m = fsim_hold();
            }
            holes[0] = hole;
            fsim_op_zone_init(&zone);
            CHECK(zone.struct_size == sizeof zone && isnan(zone.shape) && zone.vertex_count == 0 && isnan(zone.frame));
            zone.op_zone_id = 21, zone.shape = FSIM_ZONE_POLYGON;
            zone.vertices = square, zone.vertex_count = 4, zone.holes = holes, zone.hole_sizes = hole_sizes, zone.hole_count = 1;
            CHECK(fsim_world_set_op_zone(world, &zone, &reason) == FSIM_OK && reason == 0);
            fsim_op_zone_init(&back);
            CHECK(fsim_world_op_zone_count(world) == 1 && fsim_world_get_op_zone(world, 21, &back) == FSIM_OK && back.revision == 1 &&
                  back.vertex_count == 4 && back.hole_count == 1 && back.hole_sizes[0] == 3 && back.vertices[2].latitude_rad == square[2].latitude_rad);
            /* by its id: accepted, and laid out into it */
            for (k = 0; k < 10; ++k) zfields[k] = fsim_hold();
            zfields[0] = FSIM_MUST_FLY_OP_ZONE, zfields[5] = 21.0;
            CHECK(fsim_vehicle_submit_mode(world, zoned, FSIM_MODE_MUST_FLY, zfields, 10, &co, &zr) == FSIM_OK && zr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_cancel(world, zr.activity, &cr) == FSIM_OK);
            /* an ellipse given with it, 2 km ahead: entered */
            fsim_op_zone_init(&zone);
            zone.shape = FSIM_ZONE_ELLIPSE;
            zone.latitude_rad = at->latitude_rad, zone.longitude_rad = at->longitude_rad + 2600.0 / (6371000.0 * cos(at->latitude_rad));
            zone.semi_major_m = 600.0, zone.semi_minor_m = 600.0;
            for (k = 0; k < 10; ++k) zfields[k] = fsim_hold();
            zfields[0] = FSIM_MUST_FLY_ZONE;
            CHECK(fsim_vehicle_submit_must_fly(world, zoned, zfields, 10, &zone, &co, &zr) == FSIM_OK && zr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 1800) == FSIM_OK); /* (a minute) */
            CHECK(fsim_activity_get(world, zr.activity, &zi) == FSIM_OK && strcmp(fsim_activity_state_name(zi.state), "completed") == 0);
            /* malformed: its minor above its major - field 14 */
            zone.semi_minor_m = 700.0;
            CHECK(fsim_vehicle_submit_must_fly(world, zoned, zfields, 10, &zone, &co, &zr) == FSIM_OK && zr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(zr.reason), "invalid_parameter") == 0 && zr.reserved == 15); /* (the field plus one) */
            CHECK(fsim_world_remove_op_zone(world, 21) == FSIM_OK && fsim_world_remove_op_zone(world, 21) == FSIM_INVALID_ARGUMENT);
        }
        {
            /* ABI 1.44 (4.47): a route intercept - a plan of four points north, 2 km west of an aircraft flying north, the aircraft
               abeam 40 % of the leg into its third; joined where the perpendicular from it meets that leg, a point laid in for the
               join; its status and its setpoint read back; no UPDATE; a malformed one refused naming its field */
            fsim_command_result ir;
            fsim_intercept_status ist;
            fsim_plan_command_result ipr;
            fsim_route_plan ip;
            fsim_batch_command isp;
            fsim_waypoint ipts[4];
            double iopts[4], ifields[5];
            const fsim_vehicle_state* ia;
            uint32_t iv = 0;
            int32_t ireason = -1;
            int k;
            CHECK(fsim_mode_field_count(FSIM_MODE_INTERCEPT) == 5);
            spec.type = "jsbsim:c172x";
            spec.name = "intercepting";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.heading_deg = 0.0;
            spec.longitude_deg += 0.05;
            CHECK(fsim_world_create_vehicle(world, &spec, &iv) == FSIM_OK);
            ia = fsim_vehicle_state_ptr(world, iv);
            for (k = 0; k < 4; ++k) iopts[k] = fsim_hold();
            for (k = 0; k < 4; ++k) {
                fsim_waypoint_init(&ipts[k]);
                ipts[k].latitude_rad = ia->latitude_rad + (k - 2.4) * 3000.0 / 6371000.0;
                ipts[k].longitude_rad = ia->longitude_rad - 2000.0 / (6371000.0 * cos(ia->latitude_rad));
                ipts[k].altitude_m = 1500.0;
            }
            fsim_route_plan_init(&ip);
            ip.plan_id = 44, ip.version = 1;
            ip.route.fields = iopts, ip.route.count = 4, ip.route.waypoints = ipts, ip.route.waypoint_count = 4;
            fsim_plan_command_result_init(&ipr);
            CHECK(fsim_vehicle_plan_command(world, iv, 44, FSIM_PLAN_PREPARE_FOR_UPLOAD, NULL, &ipr) == FSIM_OK && ipr.completed == 1);
            CHECK(fsim_vehicle_publish_plan(world, iv, &ip, &ireason) == FSIM_OK && ireason == 0);
            CHECK(fsim_vehicle_plan_command(world, iv, 44, FSIM_PLAN_UPLOAD, NULL, &ipr) == FSIM_OK && ipr.completed == 1);
            for (k = 0; k < 5; ++k) ifields[k] = fsim_hold();
            ifields[0] = 44.0, ifields[2] = FSIM_INTERCEPT_SHORTEST_DISTANCE;
            CHECK(fsim_vehicle_submit_mode(world, iv, FSIM_MODE_INTERCEPT, ifields, 0, &co, &ir) == FSIM_INVALID_ARGUMENT); /* (its plan at least) */
            CHECK(fsim_vehicle_submit_mode(world, iv, FSIM_MODE_INTERCEPT, ifields, 5, &co, &ir) == FSIM_OK && ir.status == FSIM_COMMAND_ACCEPTED);
            fsim_intercept_status_init(&ist);
            CHECK(ist.struct_size == sizeof ist && ist.laid == -1 && isnan(ist.current.capture_time_s));
            CHECK(fsim_activity_intercept_status(world, ir.activity, &ist) == FSIM_OK && ist.plan_id == 44 && ist.joined == 3 && ist.laid == 4 &&
                  fabs((ist.join_latitude_rad - ia->latitude_rad) * 6371000.0) < 5.0);
            memset(&isp, 0, sizeof isp);
            isp.struct_size = sizeof isp;
            CHECK(fsim_activity_get_setpoint(world, ir.activity, &isp) == FSIM_OK && isp.kind == FSIM_BATCH_MODE && isp.code == FSIM_MODE_INTERCEPT &&
                  isp.count == 5 && isp.fields[0] == 44.0 && isp.fields[2] == FSIM_INTERCEPT_SHORTEST_DISTANCE && isp.waypoint_count == 5);
            CHECK(fsim_world_step(world, 30) == FSIM_OK);
            CHECK(fsim_activity_intercept_status(world, ir.activity, &ist) == FSIM_OK && ist.execution == FSIM_PLAN_EXECUTION_EXECUTING &&
                  ist.has_current == 1 && ist.current.point == 3 && ist.current.capture_distance_m > 0.0);
            CHECK(fsim_activity_update(world, ir.activity, ifields, 5, &ir) == FSIM_OK && ir.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(ir.reason), "not_updatable") == 0);
            ifields[2] = 7.0; /* (no method) */
            CHECK(fsim_vehicle_submit_mode(world, iv, FSIM_MODE_INTERCEPT, ifields, 5, &co, &ir) == FSIM_OK && ir.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(ir.reason), "invalid_parameter") == 0 && ir.reserved == 3); /* (field 2) */
            ifields[0] = 45.0, ifields[2] = fsim_hold();
            CHECK(fsim_vehicle_submit_mode(world, iv, FSIM_MODE_INTERCEPT, ifields, 5, &co, &ir) == FSIM_OK && ir.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(ir.reason), "unknown_plan") == 0);
            CHECK(fsim_activity_intercept_status(world, 12345, &ist) == FSIM_INVALID_ARGUMENT);
        }
        {
            /* ABI 1.43 (4.46): an altitude stacked marshall - two aircraft round one point given its lowest two slots, read back;
               a third, its stack's most below its next slot, refused stack_full naming its slot */
            fsim_command_result mr;
            fsim_batch_command sp;
            const fsim_vehicle_state* at;
            double mfields[13];
            uint32_t m1 = 0, m2 = 0, m3 = 0;
            int k;
            CHECK(fsim_mode_field_count(FSIM_MODE_MARSHALL) == 35);
            spec.type = "jsbsim:c172x";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.name = "marshall-1";
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &m1) == FSIM_OK);
            spec.name = "marshall-2";
            spec.latitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &m2) == FSIM_OK);
            spec.name = "marshall-3";
            spec.latitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &m3) == FSIM_OK);
            at = fsim_vehicle_state_ptr(world, m1);
            for (k = 0; k < 13; ++k) mfields[k] = fsim_hold();
            mfields[1] = at->latitude_rad + 3000.0 / 6371000.0, mfields[2] = at->longitude_rad; /* its centre, 3 km north */
            mfields[10] = 1500.0, mfields[11] = 1900.0, mfields[12] = 300.0;                  /* 1,500 to 1,900 m, 300 m apart */
            CHECK(fsim_vehicle_submit_mode(world, m1, FSIM_MODE_MARSHALL, mfields, 13, &co, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, mr.activity, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_MODE && sp.code == FSIM_MODE_MARSHALL &&
                  sp.count == 35 && sp.fields[3] == 1500.0 && sp.fields[12] == 300.0);
            CHECK(fsim_vehicle_submit_mode(world, m2, FSIM_MODE_MARSHALL, mfields, 13, &co, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, mr.activity, &sp) == FSIM_OK && sp.fields[3] == 1800.0); /* (the next slot) */
            CHECK(fsim_vehicle_submit_mode(world, m3, FSIM_MODE_MARSHALL, mfields, 13, &co, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(mr.reason), "stack_full") == 0 && mr.reserved == 4); /* (its slot: the field plus one) */
        }
        {
            /* ABI 1.42 (4.45): a must fly into a volume - a sphere kept and read back, flown by its id, then given in place of its
               own; one given with a must fly, entered; a malformed one refused naming its field from 10 */
            fsim_op_volume volume, back;
            fsim_command_result vr;
            fsim_activity_info vi;
            const fsim_vehicle_state* at;
            double vfields[10];
            uint32_t balled = 0;
            int32_t reason = -1;
            int k;
            spec.name = "must-fly-volume";
            spec.type = "jsbsim:c172x";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &balled) == FSIM_OK);
            at = fsim_vehicle_state_ptr(world, balled);
            fsim_op_volume_init(&volume);
            CHECK(volume.struct_size == sizeof volume && isnan(volume.shape) && isnan(volume.radius_m) && isnan(volume.down_ms));
            volume.op_volume_id = 61, volume.shape = FSIM_VOLUME_SPHERE, volume.radius_m = 600.0;
            volume.latitude_rad = at->latitude_rad, volume.longitude_rad = at->longitude_rad + 2600.0 / (6371000.0 * cos(at->latitude_rad));
            volume.altitude_m = 1500.0;
            CHECK(fsim_world_set_op_volume(world, &volume, &reason) == FSIM_OK && reason == 0);
            fsim_op_volume_init(&back);
            CHECK(fsim_world_op_volume_count(world) == 1 && fsim_world_get_op_volume(world, 61, &back) == FSIM_OK && back.revision == 1 &&
                  back.shape == FSIM_VOLUME_SPHERE && back.radius_m == 600.0 && isnan(back.length_m));
            /* by its id: accepted; then a volume given in place of its own */
            for (k = 0; k < 10; ++k) vfields[k] = fsim_hold();
            vfields[0] = FSIM_MUST_FLY_OP_VOLUME, vfields[5] = 61.0;
            CHECK(fsim_vehicle_submit_mode(world, balled, FSIM_MODE_MUST_FLY, vfields, 10, &co, &vr) == FSIM_OK && vr.status == FSIM_COMMAND_ACCEPTED);
            volume.op_volume_id = 0;
            for (k = 0; k < 10; ++k) vfields[k] = fsim_hold();
            vfields[0] = FSIM_MUST_FLY_VOLUME;
            CHECK(fsim_activity_update_must_fly_volume(world, vr.activity, vfields, 10, &volume, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_cancel(world, vr.activity, &cr) == FSIM_OK);
            /* given with it: entered, done once in it */
            CHECK(fsim_vehicle_submit_must_fly_volume(world, balled, vfields, 10, &volume, &co, &vr) == FSIM_OK && vr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 1800) == FSIM_OK); /* (a minute) */
            CHECK(fsim_activity_get(world, vr.activity, &vi) == FSIM_OK && strcmp(fsim_activity_state_name(vi.state), "completed") == 0);
            /* malformed: a length on a sphere - its dimensions, field 12 */
            volume.length_m = 100.0;
            CHECK(fsim_vehicle_submit_must_fly_volume(world, balled, vfields, 10, &volume, &co, &vr) == FSIM_OK && vr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(vr.reason), "invalid_parameter") == 0 && vr.reserved == 13); /* (the field plus one) */
            CHECK(fsim_world_remove_op_volume(world, 61) == FSIM_OK && fsim_world_remove_op_volume(world, 61) == FSIM_INVALID_ARGUMENT);
        }
        {
            /* ABI 1.41 (4.44): a must fly through a corridor - a line kept and read back, flown by its id, then given in place
               of its own; one given with a must fly, flown through; a malformed one refused naming its field from 10 */
            fsim_op_line line, back;
            fsim_line_vertex v[3];
            fsim_command_result lr;
            fsim_activity_info li;
            const fsim_vehicle_state* at;
            double lfields[10];
            uint32_t lined = 0;
            int32_t reason = -1;
            int k;
            const double corner[3][2] = {{0.0, 2000.0}, {0.0, 4000.0}, {2000.0, 4000.0}};
            spec.name = "must-fly-line";
            spec.type = "jsbsim:c172x";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &lined) == FSIM_OK);
            at = fsim_vehicle_state_ptr(world, lined);
            for (k = 0; k < 3; ++k) {
                fsim_line_vertex_init(&v[k]);
                v[k].latitude_rad = at->latitude_rad + corner[k][0] / 6371000.0;
                v[k].longitude_rad = at->longitude_rad + corner[k][1] / (6371000.0 * cos(at->latitude_rad));
            }
            CHECK(isnan(v[0].x_m) && isnan(v[0].altitude_m) && isnan(v[0].left_width_m));
            fsim_op_line_init(&line);
            CHECK(line.struct_size == sizeof line && isnan(line.projection) && line.vertex_count == 0 && isnan(line.frame));
            line.op_line_id = 41, line.vertices = v, line.vertex_count = 3, line.left_width_m = line.right_width_m = 500.0;
            CHECK(fsim_world_set_op_line(world, &line, &reason) == FSIM_OK && reason == 0);
            fsim_op_line_init(&back);
            CHECK(fsim_world_op_line_count(world) == 1 && fsim_world_get_op_line(world, 41, &back) == FSIM_OK && back.revision == 1 &&
                  back.vertex_count == 3 && back.vertices[2].latitude_rad == v[2].latitude_rad && back.left_width_m == 500.0);
            /* by its id: accepted; then a line given in place of its own */
            for (k = 0; k < 10; ++k) lfields[k] = fsim_hold();
            lfields[0] = FSIM_MUST_FLY_OP_LINE, lfields[5] = 41.0;
            CHECK(fsim_vehicle_submit_mode(world, lined, FSIM_MODE_MUST_FLY, lfields, 10, &co, &lr) == FSIM_OK && lr.status == FSIM_COMMAND_ACCEPTED);
            line.op_line_id = 0;
            for (k = 0; k < 10; ++k) lfields[k] = fsim_hold();
            lfields[0] = FSIM_MUST_FLY_LINE;
            CHECK(fsim_activity_update_must_fly_line(world, lr.activity, lfields, 10, &line, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_cancel(world, lr.activity, &cr) == FSIM_OK);
            /* given with it: flown through, done as its last vertex is passed */
            CHECK(fsim_vehicle_submit_must_fly_line(world, lined, lfields, 10, &line, &co, &lr) == FSIM_OK && lr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 5400) == FSIM_OK); /* (three minutes) */
            CHECK(fsim_activity_get(world, lr.activity, &li) == FSIM_OK && strcmp(fsim_activity_state_name(li.state), "completed") == 0);
            /* malformed: a negative width - field 12 */
            line.left_width_m = -1.0;
            CHECK(fsim_vehicle_submit_must_fly_line(world, lined, lfields, 10, &line, &co, &lr) == FSIM_OK && lr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(lr.reason), "invalid_parameter") == 0 && lr.reserved == 13); /* (the field plus one) */
            CHECK(fsim_world_remove_op_line(world, 41) == FSIM_OK && fsim_world_remove_op_line(world, 41) == FSIM_INVALID_ARGUMENT);
        }
        {
            /* ABI 1.39 (4.42): a must fly - an operational point kept and read back, flown over from within its window of
               bearings (from the east: its route laid out through an approach, then the point); one not kept refused */
            fsim_op_point op, back;
            fsim_batch_command msp;
            fsim_command_result mr;
            const fsim_vehicle_state* at;
            double mfields[10];
            uint32_t flier = 0;
            int32_t reason = -1;
            int k;
            spec.name = "must-fly";
            spec.type = "jsbsim:c172x";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &flier) == FSIM_OK);
            at = fsim_vehicle_state_ptr(world, flier);
            CHECK(fsim_mode_field_count(FSIM_MODE_MUST_FLY) == 10);
            fsim_op_point_init(&op);
            CHECK(op.struct_size == sizeof op && isnan(op.latitude_rad) && isnan(op.frame) && isnan(op.ingress_min_rad));
            op.op_point_id = 7;
            op.latitude_rad = at->latitude_rad + 3000.0 / 6371000.0; /* 3 km north */
            op.longitude_rad = at->longitude_rad;
            op.altitude_m = 1500.0;
            op.ingress_min_rad = 80.0 * 3.14159265358979 / 180.0, op.ingress_max_rad = 100.0 * 3.14159265358979 / 180.0;
            CHECK(fsim_world_set_op_point(world, &op, &reason) == FSIM_OK && reason == 0);
            fsim_op_point_init(&back);
            CHECK(fsim_world_op_point_count(world) == 1 && fsim_world_get_op_point_at(world, 0, &back) == FSIM_OK && back.op_point_id == 7 &&
                  back.revision == 1 && back.ingress_max_rad == op.ingress_max_rad && isnan(back.frame));
            op.op_point_id = 0; /* (no id) */
            CHECK(fsim_world_set_op_point(world, &op, &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "invalid_parameter") == 0);
            for (k = 0; k < 10; ++k) mfields[k] = fsim_hold();
            mfields[0] = FSIM_MUST_FLY_OP_POINT, mfields[5] = 7.0;
            CHECK(fsim_vehicle_submit_mode(world, flier, FSIM_MODE_MUST_FLY, mfields, 10, &co, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
            msp.struct_size = sizeof msp;
            CHECK(fsim_activity_get_setpoint(world, mr.activity, &msp) == FSIM_OK && msp.code == FSIM_MODE_MUST_FLY && msp.count == 10 &&
                  msp.fields[5] == 7.0 && msp.waypoint_count >= 2);
            CHECK(fsim_activity_cancel(world, mr.activity, &cr) == FSIM_OK);
            mfields[5] = 9.0; /* (not kept) */
            CHECK(fsim_vehicle_submit_mode(world, flier, FSIM_MODE_MUST_FLY, mfields, 10, &co, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(mr.reason), "unknown_geometry") == 0);
            CHECK(fsim_world_remove_op_point(world, 7) == FSIM_OK && fsim_world_remove_op_point(world, 7) == FSIM_INVALID_ARGUMENT);
            CHECK(fsim_world_get_op_point(world, 7, &back) == FSIM_INVALID_ARGUMENT);
        }
        {
            /* ABI 1.38 (4.41): a route plan validated without flying it - its corners' turns fit in calm air, not with 20 m/s
               behind them; modified to validate, valid; a kept plan by its id, an unknown one refused */
            fsim_waypoint pts[3];
            fsim_route_plan plan;
            fsim_plan_validation val;
            fsim_plan_validation_result res;
            fsim_plan_command_result pr;
            double options[4];
            const fsim_vehicle_state* at;
            uint32_t checked = 0;
            int32_t reason = -1;
            int k;
            const double ne[3][2] = {{0.0, 3000.0}, {1200.0, 3000.0}, {1200.0, 4200.0}};
            spec.name = "cap-validate";
            spec.type = "jsbsim:c172x";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &checked) == FSIM_OK);
            at = fsim_vehicle_state_ptr(world, checked);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            for (k = 0; k < 3; ++k) {
                fsim_waypoint_init(&pts[k]);
                pts[k].latitude_rad = at->latitude_rad + ne[k][0] / 6371000.0;
                pts[k].longitude_rad = at->longitude_rad + ne[k][1] / (6371000.0 * cos(at->latitude_rad));
                pts[k].altitude_m = 1500.0;
            }
            fsim_route_plan_init(&plan);
            plan.plan_id = 91, plan.version = 1;
            plan.route.fields = options, plan.route.count = 4, plan.route.waypoints = pts, plan.route.waypoint_count = 3;
            fsim_plan_validation_init(&val);
            CHECK(val.struct_size == sizeof val && isnan(val.wind_north_ms) && isnan(val.origin_altitude_m) && val.parts == 0);
            fsim_plan_validation_result_init(&res);
            CHECK(fsim_vehicle_validate_plan(world, checked, &plan, NULL, &res) == FSIM_OK && res.valid == 1 &&
                  res.check.status == FSIM_COMMAND_VALID);
            val.wind_north_ms = 0.0, val.wind_east_ms = 20.0;
            CHECK(fsim_vehicle_validate_plan(world, checked, &plan, &val, &res) == FSIM_OK && res.valid == 0 &&
                  res.check.status == FSIM_COMMAND_REJECTED && strcmp(fsim_reason_name(res.check.reason), "invalid_waypoint") == 0 &&
                  res.check.reserved == 1);
            val.modify_to_validate = 1;
            CHECK(fsim_vehicle_validate_plan(world, checked, &plan, &val, &res) == FSIM_OK && res.valid == 1);
            /* a kept plan, by its id */
            fsim_plan_command_result_init(&pr);
            CHECK(fsim_vehicle_plan_command(world, checked, 91, FSIM_PLAN_PREPARE_FOR_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1);
            CHECK(fsim_vehicle_publish_plan(world, checked, &plan, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_plan_command(world, checked, 91, FSIM_PLAN_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1);
            CHECK(fsim_vehicle_validate_stored_plan(world, checked, 91, NULL, &res) == FSIM_OK && res.valid == 1);
            CHECK(fsim_vehicle_validate_stored_plan(world, checked, 92, NULL, &res) == FSIM_OK && res.valid == 0 &&
                  strcmp(fsim_reason_name(res.check.reason), "unknown_plan") == 0);
            val.wind_east_ms = NAN; /* (a wind one way alone) */
            CHECK(fsim_vehicle_validate_plan(world, checked, &plan, &val, &res) == FSIM_OK && res.valid == 0 &&
                  strcmp(fsim_reason_name(res.check.reason), "invalid_parameter") == 0);
        }
        {
            /* ABI 1.37 (4.40): FA's airfields and its own plans - an airfield loaded and read back; FA's landing plan loaded,
               naming its runway, and read only to MA; a path's metadata as ABI 1.36 laid it out still read */
            fsim_waypoint pts[2];
            fsim_runway rw;
            fsim_airfield field, back;
            fsim_path_metadata paths[2];
            fsim_route_path rp[2];
            fsim_route_plan plan, got;
            fsim_plan_command_result pr;
            fsim_plan_status ps;
            double options[4];
            const fsim_vehicle_state* at;
            uint32_t fa = 0;
            int32_t reason = -1;
            int k;
            spec.name = "cap-airfields";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &fa) == FSIM_OK);
            at = fsim_vehicle_state_ptr(world, fa);
            fsim_runway_init(&rw);
            CHECK(rw.struct_size == sizeof rw && rw.runway_id == 0 && isnan(rw.direction_rad) && isnan(rw.landing.limit.altitude_m));
            rw.runway_id = 2, rw.direction_rad = 0.0, rw.available_length_m = 2500.0;
            rw.landing.start.latitude_rad = at->latitude_rad + 0.003, rw.landing.start.longitude_rad = at->longitude_rad;
            rw.landing.start.altitude_m = 12.0;
            fsim_airfield_init(&field);
            CHECK(field.struct_size == sizeof field && isnan(field.qnh_pa) && field.icao == NULL);
            field.airfield_id = 5, field.icao = "kxyz", field.qnh_pa = 101325.0, field.runways = &rw, field.runway_count = 1;
            CHECK(fsim_vehicle_load_airfield(world, fa, &field, &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "invalid_parameter") == 0);
            field.icao = "KXYZ";
            CHECK(fsim_vehicle_load_airfield(world, fa, &field, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_airfield_count(world, fa) == 1);
            fsim_airfield_init(&back);
            CHECK(fsim_vehicle_get_airfield(world, fa, 5, &back) == FSIM_OK && back.airfield_id == 5 && strcmp(back.icao, "KXYZ") == 0 &&
                  back.revision == 1 && back.runway_count == 1);
            CHECK(back.runways[0].runway_id == 2 && back.runways[0].landing.start.altitude_m == 12.0 && isnan(back.runways[0].takeoff.start.latitude_rad));
            CHECK(fsim_vehicle_get_airfield_at(world, fa, 0, &back) == FSIM_OK && back.qnh_pa == 101325.0);
            CHECK(fsim_vehicle_get_airfield(world, fa, 6, &back) == FSIM_INVALID_ARGUMENT);
            /* FA's landing plan: its landing's path names runway 2 of airfield 5 */
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            for (k = 0; k < 2; ++k) {
                fsim_waypoint_init(&pts[k]);
                pts[k].latitude_rad = at->latitude_rad + 0.001 * (k + 1), pts[k].longitude_rad = at->longitude_rad, pts[k].altitude_m = 1500.0;
            }
            for (k = 0; k < 2; ++k) fsim_route_path_init(&rp[k]);
            rp[0].id = 1, rp[0].type = FSIM_PATH_FINAL_APPROACH, rp[0].first = 0, rp[0].count = 1;
            rp[1].id = 2, rp[1].type = FSIM_PATH_LANDING, rp[1].first = 1, rp[1].count = 1;
            for (k = 0; k < 2; ++k) fsim_path_metadata_init(&paths[k]);
            CHECK(paths[0].airfield == 0 && paths[0].runway == 0);
            paths[0].path = 1, paths[0].airfield = 5, paths[0].runway = 9; /* (a runway it has not) */
            fsim_route_plan_init(&plan);
            plan.plan_id = 81, plan.version = 1;
            plan.route.fields = options, plan.route.count = 4, plan.route.waypoints = pts, plan.route.waypoint_count = 2;
            plan.route.paths = rp, plan.route.path_count = 2;
            plan.paths = paths, plan.path_count = 1;
            CHECK(fsim_vehicle_load_plan(world, fa, &plan, &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "unknown_airfield") == 0);
            paths[0].runway = 2;
            CHECK(fsim_vehicle_load_plan(world, fa, &plan, &reason) == FSIM_OK && reason == 0);
            fsim_plan_status_init(&ps);
            CHECK(fsim_vehicle_plan_status(world, fa, 81, &ps) == FSIM_OK && ps.fa_owned == 1 && ps.state == FSIM_PLAN_UPLOADED);
            fsim_plan_command_result_init(&pr);
            CHECK(fsim_vehicle_plan_command(world, fa, 81, FSIM_PLAN_PREPARE_FOR_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 0 &&
                  strcmp(fsim_reason_name(pr.reason), "read_only_plan") == 0);
            fsim_route_plan_init(&got);
            CHECK(fsim_vehicle_get_plan(world, fa, 81, &got) == FSIM_OK && got.path_count == 1 && got.paths[0].airfield == 5 && got.paths[0].runway == 2);
            /* MA's own for a landing: refused as published */
            CHECK(fsim_vehicle_plan_command(world, fa, 82, FSIM_PLAN_PREPARE_FOR_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1);
            plan.plan_id = 82;
            CHECK(fsim_vehicle_publish_plan(world, fa, &plan, &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "safety_critical_plan") == 0);
            /* a path's metadata as ABI 1.36 laid it out (no airfield, no runway): read as ever */
            plan.route.paths = NULL, plan.route.path_count = 0;
            paths[0].path = 0;
            paths[0].struct_size = (uint32_t)offsetof(fsim_path_metadata, airfield);
            CHECK(fsim_vehicle_publish_plan(world, fa, &plan, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_plan_command(world, fa, 82, FSIM_PLAN_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1);
            CHECK(fsim_vehicle_get_plan(world, fa, 82, &got) == FSIM_OK && got.path_count == 1 && got.paths[0].airfield == 0);
            {
                /* ABI 1.45 (4.58): a recovery to runway 2, then A-GRA's CleanUp and DirtyUp as UPDATEs of its configuration -
                   the C172 at 50 m/s above its flaps' 85 kt: dirtying up refused, cleaning up taken */
                const char* rnames[2] = {"airfield", "runway"};
                const double rvalues[2] = {5.0, 2.0};
                const char* cname[1] = {"configuration"};
                double cvalue[1] = {2.0};
                fsim_behavior_command rec, upd;
                fsim_command_result cr;
                memset(&rec, 0, sizeof rec);
                rec.id = "recovery", rec.param_names = rnames, rec.param_values = rvalues, rec.param_count = 2;
                CHECK(fsim_vehicle_submit_behavior(world, fa, &rec, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                CHECK(fsim_world_step(world, 1) == FSIM_OK);
                memset(&upd, 0, sizeof upd);
                upd.param_names = cname, upd.param_values = cvalue, upd.param_count = 1;
                CHECK(fsim_activity_update_behavior(world, cr.activity, &upd, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                      strcmp(fsim_reason_name(cr.reason), "unavailable") == 0);
                cvalue[0] = 3.0;
                CHECK(fsim_activity_update_behavior(world, cr.activity, &upd, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "out_of_range") == 0);
                cvalue[0] = 1.0;
                CHECK(fsim_activity_update_behavior_by(world, cr.activity, FSIM_SOURCE_POLICY, 0, &upd, &cr) == FSIM_OK &&
                      cr.status == FSIM_COMMAND_ACCEPTED);
                CHECK(fsim_activity_update_behavior(world, cr.activity, &rec, &cr) == FSIM_OK && /* (its airfield: not updatable) */
                      strcmp(fsim_reason_name(cr.reason), "invalid_parameter") == 0);
                CHECK(fsim_activity_update_behavior(world, cr.activity, NULL, &cr) == FSIM_INVALID_ARGUMENT);
                CHECK(fsim_activity_cancel(world, cr.activity, &cr) == FSIM_OK);
            }
        }
        {
            /* ABI 1.36 (4.39): route plans - prepared for upload, published, uploaded and read back with its metadata;
               prepared for activation and activated, executing once it flies, its deactivation failing while it does; FA's
               own deactivation; a plan for planning use only failing its preparation for activation */
            fsim_waypoint pts[2];
            fsim_point_metadata meta;
            fsim_path_metadata path;
            fsim_route_plan plan, back;
            fsim_plan_command_result pr;
            fsim_plan_status ps;
            double options[4];
            const fsim_vehicle_state* at;
            uint32_t planned = 0;
            int32_t reason = -1;
            int k;
            spec.name = "cap-plans";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &planned) == FSIM_OK);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, planned);
            for (k = 0; k < 2; ++k) {
                fsim_waypoint_init(&pts[k]);
                pts[k].latitude_rad = at->latitude_rad;
                pts[k].longitude_rad = at->longitude_rad + (k + 1) * 3000.0 / (6371008.8 * cos(at->latitude_rad));
                pts[k].altitude_m = 1500.0;
            }
            fsim_point_metadata_init(&meta);
            CHECK(meta.struct_size == sizeof meta && meta.remarks == NULL);
            meta.point = 1, meta.source = FSIM_POINT_OPERATOR_DEFINED, meta.locked = 1, meta.remarks = "the last", meta.fix_key = "BRAVO";
            fsim_path_metadata_init(&path);
            CHECK(isnan(path.fuel_kg) && isnan(path.initial.fields[0]));
            path.fuel_kg = 80.0, path.initial.fields[2] = 1500.0, path.transition_plan = 3;
            fsim_route_plan_init(&plan);
            CHECK(plan.struct_size == sizeof plan && plan.route.kind == FSIM_BATCH_ROUTE && plan.route.struct_size == sizeof plan.route);
            plan.plan_id = 61, plan.version = 2, plan.detailed = 1, plan.remarks_name = "east";
            plan.route.fields = options, plan.route.count = 4, plan.route.waypoints = pts, plan.route.waypoint_count = 2;
            plan.points = &meta, plan.point_count = 1, plan.paths = &path, plan.path_count = 1;
            CHECK(fsim_vehicle_publish_plan(world, planned, &plan, &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "wrong_plan_state") == 0);
            fsim_plan_command_result_init(&pr);
            CHECK(fsim_vehicle_plan_command(world, planned, 61, FSIM_PLAN_PREPARE_FOR_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1 &&
                  pr.state == FSIM_PLAN_READY_FOR_UPLOAD && pr.plan_id == 61);
            CHECK(fsim_vehicle_publish_plan(world, planned, &plan, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_plan_command(world, planned, 61, FSIM_PLAN_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1 && pr.state == FSIM_PLAN_UPLOADED);
            fsim_plan_status_init(&ps);
            CHECK(fsim_vehicle_plan_status(world, planned, 61, &ps) == FSIM_OK && ps.version == 2 && ps.revision == 1 &&
                  ps.execution == FSIM_PLAN_EXECUTION_NONE);
            CHECK(fsim_vehicle_plan_count(world, planned) == 1 && fsim_vehicle_plan_at(world, planned, 0, &ps) == FSIM_OK && ps.plan_id == 61);
            /* read back: its route and its metadata, the texts the library's */
            fsim_route_plan_init(&back);
            CHECK(fsim_vehicle_get_plan(world, planned, 61, &back) == FSIM_OK && back.plan_id == 61 && back.version == 2 && back.detailed == 1);
            CHECK(back.route.kind == FSIM_BATCH_ROUTE && back.route.waypoint_count == 2 && back.route.waypoints[1].altitude_m == 1500.0);
            CHECK(strcmp(back.remarks_name, "east") == 0 && strcmp(back.remarks, "") == 0 && back.point_count == 1 && back.path_count == 1);
            CHECK(back.points[0].point == 1 && back.points[0].source == FSIM_POINT_OPERATOR_DEFINED && back.points[0].locked == 1);
            CHECK(strcmp(back.points[0].remarks, "the last") == 0 && strcmp(back.points[0].fix_key, "BRAVO") == 0 &&
                  strcmp(back.points[0].fix_system, "") == 0);
            CHECK(back.paths[0].fuel_kg == 80.0 && back.paths[0].initial.fields[2] == 1500.0 && back.paths[0].transition_plan == 3 &&
                  isnan(back.paths[0].endurance_s));
            /* prepared for activation, activated: executing once it flies, and its deactivation fails while it does */
            CHECK(fsim_vehicle_plan_command(world, planned, 61, FSIM_PLAN_PREPARE_FOR_ACTIVATION, NULL, &pr) == FSIM_OK && pr.completed == 1 &&
                  pr.state == FSIM_PLAN_READY_FOR_ACTIVATION && pr.check.status == FSIM_COMMAND_VALID);
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_plan_command(world, planned, 61, FSIM_PLAN_ACTIVATE, &co, &pr) == FSIM_OK && pr.completed == 1 &&
                  pr.state == FSIM_PLAN_ACTIVATED && pr.check.status == FSIM_COMMAND_ACCEPTED && pr.check.activity != 0);
            CHECK(fsim_world_step(world, 10) == FSIM_OK);
            CHECK(fsim_vehicle_plan_status(world, planned, 61, &ps) == FSIM_OK && ps.execution == FSIM_PLAN_EXECUTION_EXECUTING &&
                  ps.activity == pr.check.activity);
            CHECK(fsim_vehicle_plan_command(world, planned, 61, FSIM_PLAN_DEACTIVATE, NULL, &pr) == FSIM_OK && pr.completed == 0 &&
                  pr.state == FSIM_PLAN_ACTIVATED && strcmp(fsim_reason_name(pr.reason), "plan_executing") == 0);
            /* FA's own deactivation: its activity canceled */
            CHECK(fsim_vehicle_abort_plan(world, planned, 61, 0, &pr) == FSIM_OK && pr.completed == 1 && pr.state == FSIM_PLAN_DEACTIVATED);
            CHECK(fsim_vehicle_plan_status(world, planned, 61, &ps) == FSIM_OK && ps.execution == FSIM_PLAN_EXECUTION_CANCELED &&
                  strcmp(fsim_reason_name(ps.reason), "restricted") == 0);
            /* for planning use only: its preparation for activation fails */
            plan.plan_id = 62, plan.for_planning_use_only = 1;
            CHECK(fsim_vehicle_plan_command(world, planned, 62, FSIM_PLAN_PREPARE_FOR_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1);
            CHECK(fsim_vehicle_publish_plan(world, planned, &plan, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_plan_command(world, planned, 62, FSIM_PLAN_UPLOAD, NULL, &pr) == FSIM_OK && pr.completed == 1);
            CHECK(fsim_vehicle_plan_command(world, planned, 62, FSIM_PLAN_PREPARE_FOR_ACTIVATION, NULL, &pr) == FSIM_OK && pr.completed == 0 &&
                  pr.state == FSIM_PLAN_PREPARATION_FOR_ACTIVATION_FAILED && strcmp(fsim_reason_name(pr.reason), "planning_only") == 0);
            CHECK(fsim_vehicle_remove_plan(world, planned, 62, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_plan_status(world, planned, 62, &ps) == FSIM_INVALID_ARGUMENT);
            CHECK(fsim_vehicle_plan_command(world, planned, 61, 9, NULL, &pr) == FSIM_INVALID_ARGUMENT); /* (no such command) */
            CHECK(strcmp(fsim_plan_state_name(FSIM_PLAN_READY_FOR_ACTIVATION), "ready_for_activation") == 0);
            CHECK(strcmp(fsim_plan_command_name(FSIM_PLAN_DEACTIVATE), "deactivate") == 0);
            CHECK(strcmp(fsim_plan_execution_name(FSIM_PLAN_EXECUTION_SUPERSEDED), "superseded") == 0);
            CHECK(strcmp(fsim_point_source_name(FSIM_POINT_AUTO_ROUTED), "auto_routed") == 0);
        }
        {
            /* ABI 1.35 (4.38): civil path terminators - a radius to fix's quarter circle round its centre, read back; a
               procedure turn (a leg its segment does not define) refused invalid_waypoint at its point (reserved: its index +
               1), a manual termination mid-route that nothing ends invalid_waypoint */
            fsim_waypoint pts[3];
            fsim_route_terminator rf;
            fsim_route_extras extras;
            fsim_batch_command sp;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            uint32_t arced = 0;
            int k;
            const double ne[3][2] = {{0, 3000}, {-1500, 4500}, {-4500, 4500}};
            spec.name = "cap-terminators";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &arced) == FSIM_OK);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, arced);
            for (k = 0; k < 3; ++k) {
                fsim_waypoint_init(&pts[k]);
                pts[k].latitude_rad = at->latitude_rad + ne[k][0] / 6371008.8;
                pts[k].longitude_rad = at->longitude_rad + ne[k][1] / (6371008.8 * cos(at->latitude_rad));
            }
            CHECK(isnan(pts[1].terminator));
            pts[1].terminator = FSIM_PATH_TERMINATOR_RADIUS_TO_FIX;
            fsim_route_terminator_init(&rf);
            CHECK(rf.struct_size == sizeof rf && isnan(rf.fields[0]) && isnan(rf.fields[12]));
            rf.point = 1;
            rf.fields[1] = at->latitude_rad - 1500.0 / 6371008.8;                                    /* (its centre, 1,500 m south of its start) */
            rf.fields[2] = at->longitude_rad + 3000.0 / (6371008.8 * cos(at->latitude_rad));
            rf.fields[3] = 1500.0, rf.fields[12] = 1.0;                                               /* (its radius; right) */
            fsim_route_extras_init(&extras);
            extras.terminators = &rf, extras.terminator_count = 1;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route_extras(world, arced, options, 4, pts, 3, &extras, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.terminator_count == 1 && sp.terminators[0].point == 1);
            CHECK(sp.terminators[0].fields[3] == 1500.0 && sp.terminators[0].fields[12] == 1.0 && isnan(sp.terminators[0].fields[0]));
            CHECK(sp.waypoint_count == 3 && sp.waypoints[1].terminator == FSIM_PATH_TERMINATOR_RADIUS_TO_FIX && isnan(sp.waypoints[2].terminator));
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            pts[2].terminator = FSIM_PATH_TERMINATOR_PROCEDURE_TURN_TO_INTERCEPT;
            CHECK(fsim_vehicle_submit_route_extras(world, arced, options, 4, pts, 3, &extras, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 3);
            pts[1].terminator = FSIM_PATH_TERMINATOR_FIX_TO_MANUAL_TERMINATION; /* (mid-route, no branch takes the operator's input) */
            pts[2].terminator = fsim_hold();
            CHECK(fsim_vehicle_submit_route_extras(world, arced, options, 4, pts, 3, NULL, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 2);
        }
        {
            /* ABI 1.34 (4.37): conditional branches - one out of the loop once its point has been come to twice, one the
               operator commands; read back; one on to its own point refused at its point (reserved: its index + 1), an
               endurance not implemented; the operator's input to one that takes none refused naming it */
            fsim_waypoint pts[6];
            fsim_route_path paths[2];
            fsim_route_branch br[2];
            fsim_route_extras extras;
            fsim_batch_command sp;
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            uint32_t branched = 0;
            int k;
            const double ne[6][2] = {{0, 1}, {0, 2}, {1, 3}, {2, 3}, {2, 4}, {-1, 4}};
            spec.name = "cap-branches";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &branched) == FSIM_OK);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, branched);
            for (k = 0; k < 6; ++k) {
                fsim_waypoint_init(&pts[k]);
                pts[k].latitude_rad = at->latitude_rad + ne[k][0] * 3000.0 / 6371008.8;
                pts[k].longitude_rad = at->longitude_rad + ne[k][1] * 3000.0 / (6371008.8 * cos(at->latitude_rad));
            }
            pts[1].next = 2.0, pts[4].next = 2.0;
            for (k = 0; k < 2; ++k) fsim_route_path_init(&paths[k]);
            paths[0].id = 1, paths[0].first = 0, paths[0].count = 2;
            paths[1].id = 2, paths[1].first = 2, paths[1].count = 4;
            for (k = 0; k < 2; ++k) fsim_route_branch_init(&br[k]);
            CHECK(br[0].struct_size == sizeof br[0] && isnan(br[0].fields[0]) && isnan(br[0].fields[14]));
            br[0].point = 4, br[0].fields[0] = 5.0, br[0].fields[6] = 2.0, br[0].fields[7] = FSIM_COMPARISON_GREATER_EQUAL;
            br[1].point = 3, br[1].fields[0] = 5.0, br[1].fields[8] = 1.0; /* (the operator's input) */
            fsim_route_extras_init(&extras);
            extras.paths = paths, extras.path_count = 2, extras.branches = br, extras.branch_count = 2;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route_extras(world, branched, options, 4, pts, 6, &extras, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.branch_count == 2 && sp.branches[0].point == 4);
            CHECK(sp.branches[0].fields[6] == 2.0 && sp.branches[1].fields[8] == 1.0 && isnan(sp.branches[1].fields[6]));
            CHECK(fsim_activity_command_branch(world, route_id, FSIM_SOURCE_OVERRIDE, 0, 1, 1, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_command_branch(world, route_id, FSIM_SOURCE_OVERRIDE, 0, 0, 1, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_parameter") == 0 && cr.reserved == 1);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            br[0].fields[0] = 4.0; /* (on to its own point) */
            CHECK(fsim_vehicle_submit_route_extras(world, branched, options, 4, pts, 6, &extras, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 5);
            br[0].fields[0] = 5.0, br[0].fields[14] = FSIM_CONTINGENCY_LOST_COMMS; /* (a contingency not reached yet: FA-16's) */
            CHECK(fsim_vehicle_submit_route_extras(world, branched, options, 4, pts, 6, &extras, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0 && cr.reserved == 5);
        }
        {
            /* ABI 1.33 (4.36): paths and links - two paths, the first's last on into the second, whose three points go round;
               read back, and its end points in its flight order; paths that do not tile the points refused at the point no
               path holds (reserved: its index + 1) */
            fsim_waypoint pts[5];
            fsim_route_path paths[2];
            fsim_route_extras extras;
            fsim_batch_command sp;
            fsim_end_point ends[6];
            double options[4];
            const fsim_vehicle_state* at;
            fsim_activity_id route_id;
            uint32_t linked = 0, found = 0;
            int k;
            const double ne[5][2] = {{0, 1}, {0, 2}, {1, 3}, {2, 3}, {2, 4}};
            spec.name = "cap-paths";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.02;
            CHECK(fsim_world_create_vehicle(world, &spec, &linked) == FSIM_OK);
            for (k = 0; k < 4; ++k) options[k] = fsim_hold();
            at = fsim_vehicle_state_ptr(world, linked);
            for (k = 0; k < 5; ++k) {
                fsim_waypoint_init(&pts[k]);
                pts[k].latitude_rad = at->latitude_rad + ne[k][0] * 3000.0 / 6371008.8;
                pts[k].longitude_rad = at->longitude_rad + ne[k][1] * 3000.0 / (6371008.8 * cos(at->latitude_rad));
            }
            CHECK(isnan(pts[0].next));
            pts[1].next = 2.0, pts[4].next = 2.0;
            for (k = 0; k < 2; ++k) fsim_route_path_init(&paths[k]);
            CHECK(paths[0].struct_size == sizeof paths[0] && isnan(paths[0].type));
            paths[0].id = 10, paths[0].first = 0, paths[0].count = 2, paths[0].type = FSIM_PATH_PRIMARY;
            paths[1].id = 20, paths[1].first = 2, paths[1].count = 3, paths[1].type = FSIM_PATH_INGRESS;
            fsim_route_extras_init(&extras);
            extras.paths = paths, extras.path_count = 2;
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_route_extras(world, linked, options, 4, pts, 5, &extras, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            route_id = cr.activity;
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, route_id, &sp) == FSIM_OK && sp.path_count == 2 && sp.paths[1].id == 20 && sp.paths[1].count == 3);
            CHECK(sp.waypoints[4].next == 2.0 && sp.paths[1].type == FSIM_PATH_INGRESS);
            for (k = 0; k < 6; ++k) fsim_end_point_init(&ends[k]);
            CHECK(fsim_activity_end_points(world, route_id, ends, 6, &found) == FSIM_OK && found == 6);
            CHECK(ends[0].index == 0 && ends[1].index == 1 && ends[2].index == 2 && ends[4].index == 4 && ends[5].index == 2);
            CHECK(fsim_activity_cancel(world, route_id, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            paths[1].first = 3, paths[1].count = 2;
            CHECK(fsim_vehicle_submit_route_extras(world, linked, options, 4, pts, 5, &extras, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_reason_name(cr.reason), "invalid_waypoint") == 0 && cr.reserved == 3);
        }
        {
            /* ABI 1.6: the performance, and grants over the priorities (on a, whose live activities are its policy's) */
            fsim_performance perf;
            int32_t mode = -1, reason = -1, allowed = -1, granted = -1, availability = -1;
            uint32_t rev0 = 0, rev1 = 0;
            double hsa[6], bank0 = 0.0;
            fsim_activity_id flown;
            int k;
            fsim_performance_init(&perf);
            CHECK(perf.struct_size == sizeof perf);
            CHECK(fsim_vehicle_performance(world, a, &perf) == FSIM_OK && perf.hovers == 0 && perf.max_bank_rad > 0.0);
            /* ABI 1.68: its load's limits - the least airspeed a command may ask is 1.1 times its least, at its weight now */
            /* (an aircraft with no envelope of its own has no least airspeed: both are NaN) */
            CHECK(perf.min_cas_ms != perf.min_cas_ms ? perf.least_cas_ms != perf.least_cas_ms
                                                     : fabs(perf.least_cas_ms - 1.1 * perf.min_cas_ms) < 1e-9);
            CHECK(perf.load_speed_ratio >= 1.0 && perf.load_kg == perf.load_kg);
            {
                /* a caller built before them gives the size it knows: nothing is written past it */
                fsim_performance old;
                memset(&old, 0, sizeof old);
                old.struct_size = (uint32_t)offsetof(fsim_performance, least_cas_ms);
                old.least_cas_ms = -7.0;
                CHECK(fsim_vehicle_performance(world, a, &old) == FSIM_OK && old.max_bank_rad == perf.max_bank_rad && old.least_cas_ms == -7.0);
            }
            CHECK(fsim_vehicle_performance(world, 999, &perf) != FSIM_OK);
            /* a loop's parameter changed: the performance computed afresh, and the revision counts it */
            CHECK(fsim_vehicle_controller_parameter(world, a, FSIM_LEVEL_VELOCITY, "max_bank", &bank0) == FSIM_OK);
            CHECK(fsim_vehicle_control_revision(world, a, &rev0) == FSIM_OK);
            CHECK(fsim_vehicle_set_controller_parameter(world, a, FSIM_LEVEL_VELOCITY, "max_bank", 0.45) == FSIM_OK);
            CHECK(fsim_vehicle_performance(world, a, &perf) == FSIM_OK && perf.max_bank_rad == 0.45);
            CHECK(fsim_vehicle_control_revision(world, a, &rev1) == FSIM_OK && rev1 == rev0 + 1);
            CHECK(fsim_vehicle_set_controller_parameter(world, a, FSIM_LEVEL_VELOCITY, "max_bank", bank0) == FSIM_OK);
            /* Granted: a policy's NEW needs a grant; the gate is the grant, and nothing more */
            CHECK(fsim_vehicle_control_mode(world, a, &mode) == FSIM_OK && mode == FSIM_CONTROL_OPEN);
            CHECK(fsim_vehicle_set_control_mode(world, a, FSIM_CONTROL_GRANTED) == FSIM_OK);
            CHECK(fsim_vehicle_control_mode(world, a, &mode) == FSIM_OK && mode == FSIM_CONTROL_GRANTED);
            CHECK(fsim_vehicle_set_control_mode(world, a, 5) != FSIM_OK);
            for (k = 0; k < 6; ++k) hsa[k] = fsim_hold();
            hsa[0] = 1.0; /* heading_rad */
            fsim_command_options_init(&co);
            CHECK(fsim_vehicle_submit_mode(world, a, FSIM_MODE_HSA, hsa, 6, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "not_granted") == 0);
            CHECK(fsim_vehicle_command_attitude(world, a, &att) != FSIM_OK); /* the existing entry points too */
            CHECK(fsim_vehicle_request_control(world, a, "fsim.guidance.hsa", &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_control_status(world, a, "fsim.guidance.hsa", &allowed, &granted) == FSIM_OK && allowed == 1 && granted == 1);
            CHECK(fsim_vehicle_submit_mode(world, a, FSIM_MODE_HSA, hsa, 6, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            flown = cr.activity;
            /* released: the policy lets go, its activity ends */
            CHECK(fsim_vehicle_release_control(world, a, "fsim.guidance.hsa") == FSIM_OK);
            CHECK(fsim_activity_get(world, flown, &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_CANCELED && strcmp(fsim_reason_name(ai.reason), "released") == 0);
            CHECK(fsim_vehicle_control_status(world, a, "fsim.guidance.hsa", &allowed, &granted) == FSIM_OK && granted == 0);
            /* restricted by the platform (0: "restricted"): requests and a policy's NEW refused with it */
            CHECK(fsim_vehicle_set_availability(world, a, "fsim.guidance.hsa", FSIM_TEMPORARILY_UNAVAILABLE, 0) == FSIM_OK);
            CHECK(fsim_vehicle_capability_status(world, a, "fsim.guidance.hsa", &availability, &reason) == FSIM_OK);
            CHECK(availability == FSIM_TEMPORARILY_UNAVAILABLE && strcmp(fsim_reason_name(reason), "restricted") == 0);
            CHECK(fsim_vehicle_request_control(world, a, "fsim.guidance.hsa", &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "restricted") == 0);
            CHECK(fsim_vehicle_set_availability(world, a, "fsim.guidance.hsa", FSIM_AVAILABLE, 0) == FSIM_OK);
            /* not allowed: refused; revoked with a reason: the grant gone */
            CHECK(fsim_vehicle_set_allowed(world, a, "fsim.guidance.hsa", 0) == FSIM_OK);
            CHECK(fsim_vehicle_request_control(world, a, "fsim.guidance.hsa", &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "not_allowed") == 0);
            CHECK(fsim_vehicle_set_allowed(world, a, "fsim.guidance.hsa", 1) == FSIM_OK);
            CHECK(fsim_vehicle_request_control(world, a, "fsim.guidance.hsa", &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_revoke_control(world, a, "fsim.guidance.hsa", 0) == FSIM_OK);
            CHECK(fsim_vehicle_control_status(world, a, "fsim.guidance.hsa", &allowed, &granted) == FSIM_OK && granted == 0);
            CHECK(fsim_vehicle_request_control(world, a, "fsim.guidance.nonsense", &reason) != FSIM_OK);
            CHECK(fsim_vehicle_revoke_control(world, a, "fsim.guidance.hsa", 999) != FSIM_OK);
            /* only the platform's reasons: one that would misreport an end is refused */
            for (k = 0; k < 64 && strcmp(fsim_reason_name(k), "preempted") != 0; ++k) {}
            CHECK(k < 64 && fsim_vehicle_revoke_control(world, a, "fsim.guidance.hsa", k) != FSIM_OK);
            CHECK(fsim_vehicle_set_availability(world, a, "fsim.guidance.hsa", FSIM_FAULTED, k) != FSIM_OK);
            /* UPDATE and CANCEL declare the caller's source: a policy cannot change or end the platform's */
            fsim_command_options_init(&co);
            co.source = FSIM_SOURCE_OVERRIDE;
            CHECK(fsim_vehicle_submit_mode(world, a, FSIM_MODE_HSA, hsa, 6, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            flown = cr.activity;
            CHECK(fsim_activity_update(world, flown, hsa, 6, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "authority_held") == 0 && cr.other == flown);
            CHECK(fsim_activity_cancel(world, flown, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED && cr.other == flown);
            CHECK(fsim_activity_update_as(world, flown, FSIM_SOURCE_OVERRIDE, hsa, 6, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_cancel_as(world, flown, 7, &cr) != FSIM_OK); /* no such source */
            CHECK(fsim_activity_cancel_as(world, flown, FSIM_SOURCE_OVERRIDE, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            /* back to Open: as ever */
            CHECK(fsim_vehicle_set_control_mode(world, a, FSIM_CONTROL_OPEN) == FSIM_OK);
            CHECK(fsim_vehicle_command_attitude(world, a, &att) == FSIM_OK);
        }
        {
            /* the profile: a stock c172x carries no sections */
            double value = 0.0;
            uint32_t version = 9;
            int32_t provenance = -1;
            CHECK(fsim_vehicle_profile_value(world, a, "envelope/clean/n_max", &value) == FSIM_OK && isnan(value));
            CHECK(fsim_vehicle_profile_section(world, a, "control", &version, &provenance) == FSIM_OK);
            CHECK(version == 0 && provenance == 0);
            CHECK(fsim_vehicle_profile_section(world, a, "nonsense", &version, &provenance) != FSIM_OK);
            CHECK(fsim_vehicle_profile_value(world, 999, "identity/class", &value) != FSIM_OK);
        }
        {
            /* ABI 1.7: support and availability (docs/architecture/modules/simulation/flight-autonomy.md, 4) */
            fsim_support_info si;
            fsim_capability_status cs;
            fsim_parameter_limit limits[4];
            fsim_command_result cr;
            fsim_behavior_command hover;
            uint32_t viper = 0, count = 99, n, c, found = 0;
            const uint32_t features = fsim_support_feature_count();
            CHECK(features > 100 && fsim_support_feature(0) != NULL && fsim_support_feature(features) == NULL);
            spec.name = "cap-viper";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &viper) == FSIM_OK);
            /* a physical exception: not supported, with its rule and the aircraft's evidence */
            fsim_support_info_init(&si);
            CHECK(si.struct_size == sizeof si);
            CHECK(fsim_vehicle_support(world, viper, "fsim.guidance.hover", &si) == FSIM_OK);
            CHECK(si.support == FSIM_NOT_SUPPORTED && strcmp(fsim_support_name(si.support), "not_supported") == 0);
            CHECK(si.rules == 2u && strcmp(fsim_rule_name(1), "R1") == 0 && strlen(fsim_rule_description(1)) > 0);
            CHECK(strstr(si.evidence, "vertical_flight = false") == si.evidence);
            memset(&hover, 0, sizeof hover);
            hover.id = "hover";
            CHECK(fsim_vehicle_submit_behavior(world, viper, &hover, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "not_supported") == 0);
            /* applicable, not built: the stage that builds it */
            CHECK(fsim_vehicle_support(world, viper, "fsim.guidance.curve/discretized", &si) == FSIM_OK);
            CHECK(si.support == FSIM_NOT_IMPLEMENTED && si.stage == 17);
            CHECK(fsim_vehicle_support(world, viper, "fsim.guidance.route", &si) == FSIM_OK && si.support == FSIM_PARTIAL && strlen(si.missing) > 0);
            CHECK(fsim_vehicle_support(world, viper, "fsim.guidance.warp_drive", &si) != FSIM_OK);
            /* the status as a policy is answered: what it does not offer is unavailable, with why */
            fsim_capability_status_init(&cs);
            CHECK(cs.struct_size == sizeof cs && isnan(cs.next_available_s));
            CHECK(fsim_vehicle_capability_status_info(world, viper, "fsim.guidance.hover", &cs) == FSIM_OK);
            CHECK(cs.availability == FSIM_UNAVAILABLE && strcmp(fsim_availability_name(cs.availability), "unavailable") == 0);
            CHECK(strcmp(fsim_reason_name(cs.reason), "not_supported") == 0 && cs.reasons == (1ull << cs.reason));
            CHECK(strlen(fsim_reason_description(cs.reason)) > 0);
            CHECK(fsim_vehicle_set_availability_ex(world, viper, "fsim.flight.velocity", FSIM_TEMPORARILY_UNAVAILABLE, 0, 7, 30.0) == FSIM_OK);
            CHECK(fsim_vehicle_capability_status_info(world, viper, "fsim.flight.velocity", &cs) == FSIM_OK);
            CHECK(strcmp(fsim_reason_name(cs.reason), "restricted") == 0 && cs.associated == 7 && cs.next_available_s == 30.0);
            CHECK(fsim_vehicle_capability_limits(world, viper, "fsim.support.gear", limits, 4, &count) == FSIM_OK && count == 0); /* flying */
            /* how each capability is controlled, and what supersedes a platform behaviour */
            n = fsim_vehicle_capability_count(world, viper);
            for (c = 0; c < n; ++c) {
                fsim_capability_info ci;
                CHECK(fsim_vehicle_capability(world, viper, c, &ci) == FSIM_OK);
                CHECK(fsim_vehicle_capability_accepted(world, viper, c) > 0);
                if (strcmp(ci.id, "fsim.guidance.hold") == 0) {
                    CHECK(strcmp(fsim_vehicle_capability_superseded(world, viper, c), "fsim.guidance.hsa") == 0);
                    ++found;
                }
                if (strcmp(ci.id, "fsim.envelope.protection") == 0) CHECK(fsim_vehicle_capability_accepted(world, viper, c) == FSIM_ACCEPTS_AUTO_MDF);
            }
            CHECK(found == 1);
            CHECK(fsim_vehicle_capability_accepted(world, viper, 9999) == -1 && fsim_vehicle_capability_superseded(world, viper, 9999) == NULL);
            /* a capability it does not offer: the authority calls fail, naming why */
            CHECK(fsim_vehicle_release_control(world, viper, "fsim.guidance.hover") != FSIM_OK);
            CHECK(strstr(fsim_last_error(), "not_supported") != NULL);
        }
        {
            /* ABI 1.8: the command envelope (docs/architecture/modules/simulation/flight-autonomy.md, 4.8) */
            fsim_command_options o, reject;
            fsim_command_result cr, results[3];
            fsim_command_detail d, details[3];
            fsim_command_finding f;
            fsim_command_adjustment adj;
            fsim_activity_envelope ae;
            fsim_batch_command batch[3];
            uint32_t eagle = 0, b;
            const double hold = fsim_hold();
            double hsa[6], gear[1], velocity[4];
            spec.name = "cap-eagle";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &eagle) == FSIM_OK);
            /* its id and requirements: echoed, and kept with its activity */
            fsim_command_options_init(&o);
            CHECK(o.interactive == 1 && o.validate_only == 0 && o.command_id == 0);
            o.command_id = 42;
            o.trace[0].kind = FSIM_REQUIREMENT_TASK;
            o.trace[0].id = 7;
            o.interactive = 0;
            hsa[0] = 0.5, hsa[1] = hold, hsa[2] = hold, hsa[3] = hold, hsa[4] = hold, hsa[5] = hold;
            CHECK(fsim_vehicle_submit_mode(world, eagle, FSIM_MODE_HSA, hsa, 6, &o, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            fsim_command_detail_init(&d);
            CHECK(fsim_last_command_detail(world, &d) == FSIM_OK);
            CHECK(d.new_activity == 1 && d.command_id == 42 && d.finding_count == 0 && strcmp(d.description, "") == 0);
            fsim_activity_envelope_init(&ae);
            CHECK(fsim_activity_get_envelope(world, cr.activity, &ae) == FSIM_OK);
            CHECK(ae.command_id == 42 && ae.interactive == 0 && ae.trace[0].kind == FSIM_REQUIREMENT_TASK && ae.trace[0].id == 7);
            CHECK(ae.trace[1].kind == FSIM_REQUIREMENT_NONE && strcmp(fsim_requirement_kind_name(FSIM_REQUIREMENT_TASK), "task") == 0);
            /* every finding with Reject: too fast and too high, the altitude checked first */
            fsim_command_options_init(&reject);
            reject.range = FSIM_RANGE_REJECT;
            hsa[2] = 600.0, hsa[3] = FSIM_SPEED_TRUE_AIRSPEED, hsa[4] = 25000.0;
            CHECK(fsim_vehicle_submit_mode(world, eagle, FSIM_MODE_HSA, hsa, 6, &reject, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(fsim_last_command_detail(world, &d) == FSIM_OK && d.finding_count == 2 && d.index == 4 && strlen(d.description) > 0);
            fsim_command_finding_init(&f);
            CHECK(fsim_last_command_finding(world, 1, &f) == FSIM_OK && f.index == 2 && strcmp(fsim_constraint_name(f.constraint), "max_airspeed") == 0);
            CHECK(fsim_last_command_finding(world, 2, &f) != FSIM_OK);
            /* validated with Clamp: valid, with the values it would hold; nothing flies */
            fsim_command_options_init(&o);
            o.validate_only = 1;
            CHECK(fsim_vehicle_submit_mode(world, eagle, FSIM_MODE_HSA, hsa, 6, &o, &cr) == FSIM_OK);
            CHECK(cr.status == FSIM_COMMAND_VALID && cr.activity == 0);
            CHECK(fsim_last_command_detail(world, &d) == FSIM_OK && d.adjustment_count == 2 && d.new_activity == 0);
            fsim_command_adjustment_init(&adj);
            CHECK(fsim_last_command_adjustment(world, 1, &adj) == FSIM_OK && adj.index == 2 && adj.field == -1);
            CHECK(adj.requested == 600.0 && adj.adjusted < 450.0);
            /* several NEWs at once, each answered on its own */
            memset(batch, 0, sizeof batch);
            hsa[2] = hold, hsa[3] = hold, hsa[4] = hold;
            gear[0] = 2.0; /* out of its range */
            velocity[0] = 160.0, velocity[1] = 0.0, velocity[2] = 0.5, velocity[3] = hold;
            for (b = 0; b < 3; ++b) batch[b].struct_size = sizeof batch[0];
            batch[0].kind = FSIM_BATCH_MODE, batch[0].code = FSIM_MODE_HSA, batch[0].fields = hsa, batch[0].count = 6;
            batch[1].kind = FSIM_BATCH_SUPPORT, batch[1].code = FSIM_SUPPORT_GEAR, batch[1].fields = gear, batch[1].count = 1, batch[1].options = &reject;
            batch[2].kind = FSIM_BATCH_LEVEL, batch[2].code = FSIM_LEVEL_VELOCITY, batch[2].fields = velocity, batch[2].count = 4;
            fsim_command_options_init(&o);
            o.command_id = 3;
            batch[2].options = &o;
            for (b = 0; b < 3; ++b) fsim_command_detail_init(&details[b]);
            CHECK(fsim_vehicle_submit_batch(world, eagle, batch, 3, results, details) == FSIM_OK);
            CHECK(results[0].status == FSIM_COMMAND_ACCEPTED && results[2].status == FSIM_COMMAND_ACCEPTED);
            CHECK(results[1].status == FSIM_COMMAND_REJECTED && strcmp(fsim_reason_name(results[1].reason), "out_of_range") == 0);
            CHECK(details[1].finding_count == 1 && details[1].index == 0 && details[0].new_activity == 1 && details[2].command_id == 3);
            CHECK(fsim_vehicle_submit_batch(world, eagle, batch, 3, results, NULL) == FSIM_OK); /* (the details are optional) */
            batch[2].count = 1; /* malformed: none is made */
            CHECK(fsim_vehicle_submit_batch(world, eagle, batch, 3, results, NULL) != FSIM_OK);
        }
        {
            /* ABI 1.9: ranks, queues and time windows (docs/architecture/modules/simulation/flight-autonomy.md, 4.9) */
            fsim_command_options o;
            fsim_command_result held, waits, later, cr;
            fsim_activity_envelope ae;
            uint32_t falcon = 0, precedence = 99;
            const double hold = fsim_hold();
            double velocity[4], hsa[6];
            spec.name = "cap-falcon";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &falcon) == FSIM_OK);
            fsim_command_options_init(&o);
            CHECK(o.interrupt == 1 && o.rank_priority == 0 && o.precedence_override == FSIM_NO_PRECEDENCE_OVERRIDE && isnan(o.start_not_before));
            velocity[0] = 160.0, velocity[1] = 0.0, velocity[2] = 1.5, velocity[3] = hold;
            o.rank_priority = 1;
            CHECK(fsim_vehicle_submit(world, falcon, FSIM_LEVEL_VELOCITY, velocity, 4, &o, &held) == FSIM_OK && held.status == FSIM_COMMAND_ACCEPTED);
            CHECK((held.flags & FSIM_COMMAND_DEFERRED) == 0);
            /* ranked behind what flies: it waits, the answer naming what for */
            hsa[0] = 1.0, hsa[1] = hold, hsa[2] = hold, hsa[3] = hold, hsa[4] = hold, hsa[5] = hold;
            o.rank_priority = 5, o.rank_precedence = 2;
            CHECK(fsim_vehicle_submit_mode(world, falcon, FSIM_MODE_HSA, hsa, 6, &o, &waits) == FSIM_OK && waits.status == FSIM_COMMAND_ACCEPTED);
            CHECK((waits.flags & FSIM_COMMAND_DEFERRED) != 0 && waits.other == held.activity);
            fsim_activity_envelope_init(&ae);
            CHECK(fsim_activity_get_envelope(world, waits.activity, &ae) == FSIM_OK);
            CHECK(ae.waiting == FSIM_WAIT_QUEUED && ae.basis == FSIM_BASIS_PLANNED && ae.waiting_for == held.activity);
            CHECK(ae.rank_priority == 5 && ae.rank_precedence == 2 && ae.interrupt == 1 && ae.precedence == 0 && isnan(ae.end_not_after));
            CHECK(strcmp(fsim_activity_wait_name(ae.waiting), "queued") == 0 && strcmp(fsim_activity_basis_name(ae.basis), "planned") == 0);
            /* what it waits for ends: it starts */
            CHECK(fsim_activity_cancel(world, held.activity, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            CHECK(fsim_activity_get_envelope(world, waits.activity, &ae) == FSIM_OK && ae.waiting == FSIM_WAIT_NONE && ae.basis == FSIM_BASIS_ACTUAL);
            /* a start window: scheduled; the capability's precedence the platform's */
            fsim_command_options_init(&o);
            o.start_not_before = fsim_world_time(world) + 1.0;
            o.criticality = FSIM_CRITICAL_START;
            CHECK(fsim_vehicle_submit(world, falcon, FSIM_LEVEL_VELOCITY, velocity, 4, &o, &later) == FSIM_OK && (later.flags & FSIM_COMMAND_DEFERRED) != 0);
            CHECK(fsim_activity_get_envelope(world, later.activity, &ae) == FSIM_OK && ae.waiting == FSIM_WAIT_SCHEDULED && ae.criticality == FSIM_CRITICAL_START);
            CHECK(strcmp(fsim_time_criticality_name(FSIM_CRITICAL_START_AND_END), "start_and_end") == 0);
            CHECK(fsim_world_step(world, (uint32_t)(1.1 / fsim_world_step_seconds(world)) + 1) == FSIM_OK);
            CHECK(fsim_activity_get_envelope(world, later.activity, &ae) == FSIM_OK && ae.waiting == FSIM_WAIT_NONE);
            CHECK(fsim_vehicle_set_capability_precedence(world, falcon, "fsim.flight.velocity", 3) == FSIM_OK);
            CHECK(fsim_vehicle_capability_precedence(world, falcon, "fsim.flight.velocity", &precedence) == FSIM_OK && precedence == 3);
            CHECK(fsim_vehicle_set_capability_precedence(world, falcon, "fsim.guidance.hover", 1) != FSIM_OK); /* (not offered: why) */
            /* a policy's precedence override is refused; an end window already closed cannot be met */
            fsim_command_options_init(&o);
            o.precedence_override = 0;
            CHECK(fsim_vehicle_submit(world, falcon, FSIM_LEVEL_VELOCITY, velocity, 4, &o, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "not_allowed") == 0);
            fsim_command_options_init(&o);
            o.end_not_after = fsim_world_time(world);
            CHECK(fsim_vehicle_submit(world, falcon, FSIM_LEVEL_VELOCITY, velocity, 4, &o, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "time_constraint") == 0);
        }
        {
            /* ABI 1.10: activity commands (docs/architecture/modules/simulation/flight-autonomy.md, 4.10) */
            fsim_command_options o;
            fsim_command_result flying, cr;
            fsim_activity_info ai;
            uint32_t hawk = 0;
            const double hold = fsim_hold();
            double velocity[4];
            spec.name = "cap-hawk";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &hawk) == FSIM_OK);
            velocity[0] = 160.0, velocity[1] = 0.0, velocity[2] = 1.5, velocity[3] = hold;
            fsim_command_options_init(&o);
            CHECK(fsim_vehicle_submit(world, hawk, FSIM_LEVEL_VELOCITY, velocity, 4, &o, &flying) == FSIM_OK && flying.status == FSIM_COMMAND_ACCEPTED);
            /* disabled: live, kept, flying nothing; enabled again; re-ranked; deleted for good */
            CHECK(fsim_activity_command(world, flying.activity, FSIM_ACTIVITY_DISABLE, 0, 0, FSIM_SOURCE_POLICY, 0, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get(world, flying.activity, &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_DISABLED && isnan(ai.end_time));
            CHECK(strcmp(fsim_activity_state_name(FSIM_ACTIVITY_DISABLED), "disabled") == 0);
            CHECK(fsim_activity_command(world, flying.activity, FSIM_ACTIVITY_ENABLE, 0, 0, FSIM_SOURCE_POLICY, 0, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get(world, flying.activity, &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_PENDING);
            CHECK(fsim_activity_command(world, flying.activity, FSIM_ACTIVITY_CHANGE_RANK, 2, 1, FSIM_SOURCE_POLICY, 0, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_command(world, flying.activity, FSIM_ACTIVITY_DELETE, 0, 0, FSIM_SOURCE_POLICY, 0, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get(world, flying.activity, &ai) == FSIM_OK && ai.state == FSIM_ACTIVITY_DELETED && strcmp(fsim_activity_state_name(ai.state), "deleted") == 0);
            CHECK(fsim_activity_command(world, flying.activity, FSIM_ACTIVITY_ENABLE, 0, 0, FSIM_SOURCE_POLICY, 0, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "activity_ended") == 0);
            /* one whose command takes none refuses them */
            fsim_command_options_init(&o);
            o.interactive = 0;
            CHECK(fsim_vehicle_submit(world, hawk, FSIM_LEVEL_VELOCITY, velocity, 4, &o, &flying) == FSIM_OK && flying.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_command(world, flying.activity, FSIM_ACTIVITY_RESET, 0, 0, FSIM_SOURCE_POLICY, 0, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "not_interactive") == 0);
            CHECK(fsim_activity_command(world, flying.activity, 99, 0, 0, FSIM_SOURCE_POLICY, 0, &cr) != FSIM_OK); /* (no such command) */
            CHECK(strcmp(fsim_activity_command_name(FSIM_ACTIVITY_UNASSIGN), "unassign") == 0);
        }
        {
            /* ABI 1.11: flight tasks and suggestions (docs/architecture/modules/simulation/flight-autonomy.md, 4.11) */
            fsim_batch_command task;
            fsim_command_options o;
            fsim_command_result cr;
            fsim_command_detail d;
            fsim_task_status ts;
            fsim_activity_envelope ae;
            uint32_t kestrel = 0;
            int32_t reason = -1;
            const double hold = fsim_hold();
            double hsa[6];
            spec.name = "cap-kestrel";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &kestrel) == FSIM_OK);
            hsa[0] = 1.0, hsa[1] = hold, hsa[2] = hold, hsa[3] = hold, hsa[4] = hold, hsa[5] = hold;
            memset(&task, 0, sizeof task);
            task.struct_size = sizeof task;
            task.kind = FSIM_BATCH_MODE, task.code = FSIM_MODE_HSA, task.fields = hsa, task.count = 6;
            CHECK(fsim_vehicle_store_task(world, kestrel, 5, &task, 1, fsim_hold(), &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_store_task(world, kestrel, 6, &task, 3, 1.0, &reason) == FSIM_OK && strcmp(fsim_reason_name(reason), "invalid_parameter") == 0);
            fsim_task_status_init(&ts);
            CHECK(fsim_vehicle_task_status(world, kestrel, 5, &ts) == FSIM_OK && ts.state == FSIM_TASK_AWAITING_EXECUTION && ts.runs == 1);
            fsim_command_options_init(&o);
            o.command_id = 9;
            CHECK(fsim_vehicle_command_task(world, kestrel, 5, &o, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_vehicle_task_status(world, kestrel, 5, &ts) == FSIM_OK && ts.state == FSIM_TASK_EXECUTION_PENDING && ts.activity == cr.activity);
            CHECK(ts.command_id == 9 && strcmp(fsim_task_state_name(ts.state), "execution_pending") == 0);
            fsim_activity_envelope_init(&ae);
            CHECK(fsim_activity_get_envelope(world, cr.activity, &ae) == FSIM_OK && ae.run == 1 && ae.runs == 1 && ae.trace[0].kind == FSIM_REQUIREMENT_TASK);
            CHECK(fsim_vehicle_command_task(world, kestrel, 5, NULL, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "task_active") == 0);
            CHECK(fsim_vehicle_cancel_task(world, kestrel, 5, FSIM_SOURCE_POLICY, 0, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
            CHECK(fsim_vehicle_task_status(world, kestrel, 5, &ts) == FSIM_OK && ts.state == FSIM_TASK_CANCELED);
            CHECK(fsim_vehicle_task_count(world, kestrel) == 1 && fsim_vehicle_task_at(world, kestrel, 0, &ts) == FSIM_OK && ts.task_id == 5);
            CHECK(fsim_vehicle_remove_task(world, kestrel, 5, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_task_status(world, kestrel, 5, &ts) != FSIM_OK);
            /* refused, what Clamp would fly is suggested as a task */
            fsim_command_options_init(&o);
            o.range = FSIM_RANGE_REJECT;
            hsa[2] = 600.0, hsa[3] = FSIM_SPEED_TRUE_AIRSPEED;
            CHECK(fsim_vehicle_submit_mode(world, kestrel, FSIM_MODE_HSA, hsa, 6, &o, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            fsim_command_detail_init(&d);
            CHECK(fsim_last_command_detail(world, &d) == FSIM_OK && (d.suggestion & FSIM_SUGGESTED_TASK) != 0);
            CHECK(fsim_vehicle_task_status(world, kestrel, d.suggestion, &ts) == FSIM_OK && ts.suggested == 1);
            CHECK(fsim_vehicle_command_task(world, kestrel, d.suggestion, &o, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
        }
        {
            /* ABI 1.12: reports - an activity's setpoint read back, its end points, the commanded state grown
             * (docs/architecture/modules/simulation/flight-autonomy.md, 4.12) */
            fsim_batch_command sp;
            fsim_command_result cr;
            fsim_end_point points[4];
            fsim_commanded_state cs;
            fsim_waypoint route[3];
            fsim_bezier_segment piece;
            const fsim_vehicle_state* st;
            uint32_t merlin = 0, count = 0, i;
            const double hold = fsim_hold();
            double hsa[6], options[4] = {0.0, 0.0, 0.0, 0.0}, curve[8];
            spec.name = "cap-merlin";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &merlin) == FSIM_OK);
            CHECK(fsim_world_step(world, 5) == FSIM_OK);
            /* an hsa, read back completed; the commanded altitude in its reference */
            hsa[0] = 1.0, hsa[1] = hold, hsa[2] = hold, hsa[3] = hold, hsa[4] = 3200.0, hsa[5] = FSIM_ALTITUDE_MSL;
            CHECK(fsim_vehicle_submit_mode(world, merlin, FSIM_MODE_HSA, hsa, 6, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_MODE && sp.code == FSIM_MODE_HSA);
            CHECK(sp.count == 8 && sp.fields[0] == 1.0 && sp.fields[4] == 3200.0 && sp.fields[3] == FSIM_SPEED_TRUE_AIRSPEED && sp.options == NULL);
            CHECK(isnan(sp.fields[6]));                         /* (no speed optimisation) */
            CHECK(sp.fields[7] == FSIM_DIRECTION_TRUE_NORTH); /* (1.20: its heading from true north, as it was given none) */
            CHECK(fsim_activity_end_points(world, cr.activity, points, 0, &count) == FSIM_OK && count == 0);
            CHECK(fsim_world_step(world, 2) == FSIM_OK);
            fsim_commanded_state_init(&cs);
            CHECK(isnan(cs.north_acceleration_ms2) && isnan(cs.altitude_m));
            CHECK(fsim_vehicle_commanded(world, merlin, &cs) == FSIM_OK && cs.altitude_m == 3200.0 && cs.altitude_reference == FSIM_ALTITUDE_MSL);
            CHECK(!isnan(cs.north_acceleration_ms2) && !isnan(cs.down_acceleration_ms2));
            /* a caller built before 1.12 is given what its header has */
            fsim_commanded_state_init(&cs);
            cs.struct_size = (uint32_t)offsetof(fsim_commanded_state, north_acceleration_ms2);
            CHECK(fsim_vehicle_commanded(world, merlin, &cs) == FSIM_OK && isnan(cs.north_acceleration_ms2) && !isnan(cs.load_factor_g));
            /* a route: its waypoints read back, its end points */
            st = fsim_vehicle_state_ptr(world, merlin);
            CHECK(st != NULL);
            for (i = 0; i < 3; ++i) {
                fsim_waypoint_init(&route[i]);
                route[i].latitude_rad = st->latitude_rad + 0.0005 * (i + 1);
                route[i].longitude_rad = st->longitude_rad + 0.0008;
                route[i].altitude_m = 3100.0;
                route[i].id = 20 + i;
            }
            CHECK(fsim_vehicle_submit_route(world, merlin, options, 4, route, 3, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_ROUTE && sp.waypoint_count == 3);
            CHECK(sp.waypoints[2].id == 22 && sp.waypoints[2].altitude_m == 3100.0 && sp.waypoints[0].struct_size == sizeof(fsim_waypoint));
            for (i = 0; i < 4; ++i) fsim_end_point_init(&points[i]);
            CHECK(fsim_activity_end_points(world, cr.activity, points, 4, &count) == FSIM_OK && count == 3);
            CHECK(points[0].kind == FSIM_END_POINT_TURN_POINT && points[0].id == 20 && points[2].kind == FSIM_END_POINT_WAYPOINT && points[2].index == 2);
            CHECK(strcmp(fsim_end_point_kind_name(points[2].kind), "waypoint") == 0 && isnan(points[2].turn));
            /* a curve: its reference in its fields, its segments */
            for (i = 0; i < 8; ++i) curve[i] = hold;
            fsim_bezier_segment_init(&piece);
            for (i = 0; i < 6; ++i) piece.north[i] = 400.0 * i;
            CHECK(fsim_vehicle_submit_curve(world, merlin, curve, 8, &piece, 1, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_CURVE && sp.segment_count == 1);
            CHECK(sp.count == 20 && !isnan(sp.fields[0]) && sp.segments[0].north[5] == 2000.0); /* (1.25: its reference's fields after its eight) */
            /* named controllers: one holds a grant, its NEW flies, another's calls are refused */
            {
                fsim_command_options oc;
                fsim_activity_envelope env;
                uint32_t holder = 99;
                int32_t granted = -1, why = -1;
                const double east[6] = {1.57, NAN, NAN, NAN, NAN, NAN};
                CHECK(fsim_vehicle_set_control_mode(world, merlin, FSIM_CONTROL_GRANTED) == FSIM_OK);
                CHECK(fsim_vehicle_request_control_by(world, merlin, "fsim.guidance.hsa", 7, &why) == FSIM_OK && why == 0);
                CHECK(fsim_vehicle_control_holder(world, merlin, "fsim.guidance.hsa", &granted, &holder) == FSIM_OK && granted == 1 && holder == 7);
                CHECK(fsim_vehicle_request_control_by(world, merlin, "fsim.guidance.hsa", 8, &why) == FSIM_OK &&
                      strcmp(fsim_reason_name(why), "authority_held") == 0);
                fsim_command_options_init(&oc);
                CHECK(oc.controller == 0);
                CHECK(fsim_vehicle_submit_mode(world, merlin, FSIM_MODE_HSA, east, 6, &oc, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "not_granted") == 0);
                oc.controller = 7;
                CHECK(fsim_vehicle_submit_mode(world, merlin, FSIM_MODE_HSA, east, 6, &oc, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                fsim_activity_envelope_init(&env);
                CHECK(fsim_activity_get_envelope(world, cr.activity, &env) == FSIM_OK && env.controller == 7);
                {
                    const fsim_activity_id mine = cr.activity;
                    CHECK(fsim_activity_cancel_by(world, mine, FSIM_SOURCE_POLICY, 8, &cr) == FSIM_OK && strcmp(fsim_reason_name(cr.reason), "authority_held") == 0);
                    CHECK(fsim_activity_update_by(world, mine, FSIM_SOURCE_POLICY, 7, east, 6, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                    CHECK(fsim_activity_command(world, mine, FSIM_ACTIVITY_DISABLE, 0, 0, FSIM_SOURCE_POLICY, 8, &cr) == FSIM_OK &&
                          strcmp(fsim_reason_name(cr.reason), "authority_held") == 0);
                    CHECK(fsim_vehicle_release_control_by(world, merlin, "fsim.guidance.hsa", 8, &why) == FSIM_OK && strcmp(fsim_reason_name(why), "not_granted") == 0);
                    CHECK(fsim_vehicle_release_control_by(world, merlin, "fsim.guidance.hsa", 7, &why) == FSIM_OK && why == 0);
                    CHECK(fsim_activity_get_setpoint(world, mine, &sp) == FSIM_INVALID_ARGUMENT); /* (released: ended) */
                }
                CHECK(fsim_vehicle_set_control_mode(world, merlin, FSIM_CONTROL_OPEN) == FSIM_OK);
            }
            /* a support command (the flaps: its gear above its placard, docs/architecture/modules/simulation/flight-autonomy.md 4.57); one not live */
            {
                const double up[1] = {0.0};
                fsim_activity_id gone = cr.activity;
                CHECK(fsim_vehicle_submit_support(world, merlin, FSIM_SUPPORT_FLAPS, up, 1, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.kind == FSIM_BATCH_SUPPORT && sp.code == FSIM_SUPPORT_FLAPS);
                CHECK(sp.count == 1 && sp.fields[0] == 0.0);
                CHECK(fsim_activity_cancel(world, gone, &cr) == FSIM_OK);
                CHECK(fsim_activity_get_setpoint(world, gone, &sp) == FSIM_INVALID_ARGUMENT);
            }
        }
        {
            /* ABI 1.13: the navigation report - its fuel, endurance, playtime to a recovery point, contingency
             * (docs/architecture/modules/simulation/flight-autonomy.md, 4.14) */
            fsim_navigation_report nr;
            fsim_navigation_settings ns, got;
            uint32_t navigator = 0;
            spec.name = "cap-navigator";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &navigator) == FSIM_OK);
            CHECK(fsim_world_step(world, 5) == FSIM_OK);
            fsim_navigation_report_init(&nr);
            CHECK(nr.struct_size == sizeof nr && isnan(nr.remaining) && isnan(nr.playtime_s) && nr.energy == FSIM_ENERGY_UNKNOWN);
            CHECK(fsim_vehicle_navigation_report(world, navigator, &nr) == FSIM_OK);
            CHECK(nr.energy == FSIM_ENERGY_FUEL && nr.fuel_kg == nr.remaining && nr.remaining > 0.0 && nr.capacity >= nr.remaining);
            CHECK(nr.percent > 90.0 && nr.consumption > 0.0 && fabs(nr.endurance_s - nr.remaining / nr.consumption) < 1e-6 * nr.endurance_s);
            CHECK(fabs(nr.reserve - 0.1 * nr.capacity) < 1e-9 * nr.capacity && isnan(nr.playtime_s) && isnan(nr.return_distance_m));
            CHECK(nr.contingency == FSIM_CONTINGENCY_NORMAL && nr.starved == 0);
            CHECK(fsim_vehicle_navigation_report(world, 999, &nr) != FSIM_OK);
            CHECK(strcmp(fsim_energy_name(FSIM_ENERGY_BATTERY), "battery") == 0 && strcmp(fsim_energy_name(9), "?") == 0);
            CHECK(strcmp(fsim_contingency_name(FSIM_CONTINGENCY_FLIGHT_CRITICAL), "FLIGHT_CRITICAL") == 0);
            CHECK(strcmp(fsim_contingency_name(-1), "?") == 0);
            /* a recovery point: the playtime to it */
            fsim_navigation_settings_init(&ns);
            CHECK(ns.struct_size == sizeof ns && ns.recovery == 0 && ns.reserve_fraction == 0.1 && isnan(ns.latitude_deg));
            ns.recovery = 1;
            ns.latitude_deg = spec.latitude_deg;
            ns.longitude_deg = spec.longitude_deg - 0.2;
            ns.altitude_msl_m = 300.0;
            CHECK(fsim_vehicle_set_navigation(world, navigator, &ns) == FSIM_OK);
            fsim_navigation_settings_init(&got);
            CHECK(fsim_vehicle_get_navigation(world, navigator, &got) == FSIM_OK && got.recovery == 1 && got.longitude_deg == ns.longitude_deg);
            CHECK(fsim_vehicle_navigation_report(world, navigator, &nr) == FSIM_OK);
            CHECK(nr.return_distance_m > 15000.0 && nr.return_tas_ms > 0.0 && nr.return_consumption > 0.0);
            CHECK(nr.playtime_s > 0.0 && nr.playtime_s < nr.endurance_s);
            /* what it refuses: a reserve outside [0, 1), a point off the Earth, a short struct, no such vehicle */
            ns.reserve_fraction = 1.0;
            CHECK(fsim_vehicle_set_navigation(world, navigator, &ns) != FSIM_OK);
            ns.reserve_fraction = 0.2;
            ns.latitude_deg = 95.0;
            CHECK(fsim_vehicle_set_navigation(world, navigator, &ns) != FSIM_OK);
            ns.latitude_deg = spec.latitude_deg;
            ns.struct_size = (uint32_t)offsetof(fsim_navigation_settings, reserve_fraction);
            CHECK(fsim_vehicle_set_navigation(world, navigator, &ns) != FSIM_OK);
            ns.struct_size = sizeof ns;
            CHECK(fsim_vehicle_set_navigation(world, 999, &ns) != FSIM_OK);
            CHECK(fsim_vehicle_get_navigation(world, 999, &got) != FSIM_OK);
            CHECK(fsim_vehicle_get_navigation(world, navigator, &got) == FSIM_OK && got.reserve_fraction == 0.1); /* (kept) */
            /* a caller whose struct ends earlier is given what its header has */
            fsim_navigation_report_init(&nr);
            nr.struct_size = (uint32_t)offsetof(fsim_navigation_report, contingency);
            nr.contingency = 77;
            CHECK(fsim_vehicle_navigation_report(world, navigator, &nr) == FSIM_OK && nr.contingency == 77 && nr.playtime_s > 0.0);
        }
        {
            /* ABI 1.14: the performance profile - a flight mode's guard rails at the condition now
             * (docs/architecture/modules/simulation/flight-autonomy.md, 4.15) */
            fsim_performance_profile pp;
            int32_t why = -1;
            uint32_t viper = 0, k;
            spec.name = "cap-profiled";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &viper) == FSIM_OK);
            CHECK(fsim_world_step(world, 300) == FSIM_OK); /* (10 s: spawned in the air with its gear down, it retracts it) */
            fsim_performance_profile_init(&pp);
            CHECK(pp.struct_size == sizeof pp && isnan(pp.max_altitude_msl_m) && pp.max_airspeed == NULL && pp.max_airspeed_count == 0);
            CHECK(fsim_vehicle_performance_profile(world, viper, FSIM_FLIGHT_MODE_HSA_CSA, &pp, &why) == FSIM_OK && why == 0);
            CHECK(pp.mode == FSIM_FLIGHT_MODE_HSA_CSA && pp.energy == FSIM_ENERGY_FUEL && pp.clean == 1 && pp.gear_down == 0);
            CHECK(pp.weight_kg > 0.0 && fabs(pp.altitude_msl_m - 3000.0) < 200.0);
            CHECK(pp.max_airspeed_count >= 3 && pp.max_airspeed != NULL && pp.min_airspeed_count == pp.max_airspeed_count);
            for (k = 0; k < pp.max_airspeed_count; ++k)
                CHECK(pp.max_airspeed[k].value > pp.min_airspeed[k].value && pp.max_airspeed[k].altitude_msl_m == pp.min_airspeed[k].altitude_msl_m);
            CHECK(pp.best_range_airspeed_count > 0 && pp.best_range_airspeed[0].value > pp.min_airspeed[0].value);
            CHECK(pp.excess_power_count >= 48 && pp.excess_power[0].climb_ms > 0.0 && pp.excess_power[0].tas_ms > 0.0);
            CHECK(pp.burn_count > 0 && pp.burn[0].value > 0.0);
            CHECK(pp.min_acceleration_count > 0 && pp.min_acceleration[0].z_ms2 < -9.8); /* (a pull: body z up) */
            CHECK(pp.max_deceleration_count > 0 && pp.max_deceleration[0].x_ms2 < 0.0);
            CHECK(pp.max_orientation_count == 1 && pp.max_orientation[0].roll_rad > 0.0 && isnan(pp.max_orientation[0].yaw_rad));
            CHECK(pp.max_orientation_rate_count == 1 && pp.max_altitude_msl_m > 10000.0 && isnan(pp.min_altitude_msl_m));
            CHECK(pp.max_turn_rate_rad_s > 0.0 && pp.max_climb_rate_ms > 0.0);
            CHECK(fsim_vehicle_performance_profile(world, viper, FSIM_FLIGHT_MODE_CURVE_FOLLOWING, &pp, NULL) == FSIM_OK && pp.mode == FSIM_FLIGHT_MODE_CURVE_FOLLOWING);
            /* what has none: another mode, no such vehicle, not a mode */
            CHECK(fsim_vehicle_performance_profile(world, viper, FSIM_FLIGHT_MODE_LOITER, &pp, &why) != FSIM_OK && strcmp(fsim_reason_name(why), "invalid_parameter") == 0);
            CHECK(fsim_vehicle_performance_profile(world, 999, FSIM_FLIGHT_MODE_HSA_CSA, &pp, &why) != FSIM_OK && strcmp(fsim_reason_name(why), "unknown_vehicle") == 0);
            CHECK(fsim_vehicle_performance_profile(world, viper, 99, &pp, NULL) != FSIM_OK);
        }
        {
            /* ABI 1.15: speed optimisation - an hsa's seventh field and a pattern's thirteenth: the performance
             * tables' best speed, flown at the altitude and weight now (docs/architecture/modules/simulation/flight-autonomy.md, 4.17) */
            fsim_activity_progress progress;
            fsim_batch_command sp;
            fsim_command_result cr;
            uint32_t cruiser = 0, stock = 0;
            const double hold = fsim_hold();
            double hsa[7], faster[7], pattern[13];
            int k;
            spec.name = "cap-cruiser";
            spec.type = "jsbsim:f16c";
            spec.altitude_msl_m = 3000.0;
            spec.airspeed_ms = 160.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &cruiser) == FSIM_OK);
            CHECK(fsim_world_step(world, 30) == FSIM_OK);
            for (k = 0; k < 7; ++k) hsa[k] = faster[k] = hold;
            hsa[0] = 1.0, hsa[6] = FSIM_SPEED_MAX_ENDURANCE;
            CHECK(fsim_vehicle_submit_mode(world, cruiser, FSIM_MODE_HSA, hsa, 7, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            memset(&sp, 0, sizeof sp);
            sp.struct_size = sizeof sp;
            CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.count == 8 && sp.fields[6] == FSIM_SPEED_MAX_ENDURANCE);
            CHECK(sp.fields[3] == FSIM_SPEED_TRUE_AIRSPEED && sp.fields[2] > 50.0 && sp.fields[2] < 250.0); /* resolved: the optimum as given */
            CHECK(fsim_world_step(world, 2) == FSIM_OK);
            fsim_activity_progress_init(&progress);
            CHECK(fsim_activity_get_progress(world, cr.activity, &progress) == FSIM_OK && progress.speed_reference == FSIM_SPEED_TRUE_AIRSPEED);
            CHECK(fabs(progress.speed_ms - sp.fields[2]) < 5.0); /* (the optimum now: the same tables, a little lighter and lower) */
            /* a speed replaces it */
            faster[2] = 200.0;
            CHECK(fsim_activity_update(world, cr.activity, faster, 7, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.fields[2] == 200.0 && isnan(sp.fields[6]));
            /* a pattern's, the same */
            for (k = 0; k < 13; ++k) pattern[k] = hold;
            pattern[12] = FSIM_SPEED_LONG_RANGE_CRUISE;
            CHECK(fsim_vehicle_submit_mode(world, cruiser, FSIM_MODE_PATTERN, pattern, 13, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp) == FSIM_OK && sp.count == 35 && sp.fields[12] == FSIM_SPEED_LONG_RANGE_CRUISE); /* (1.23: 35) */
            /* a stock aircraft has no performance tables to fly one from: not implemented, the field named */
            spec.name = "cap-stock";
            spec.type = "jsbsim:c172x";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 55.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &stock) == FSIM_OK);
            CHECK(fsim_vehicle_submit_mode(world, stock, FSIM_MODE_HSA, hsa, 7, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "not_implemented") == 0 && cr.reserved == 7); /* (field 6, plus one) */
        }
        {
            /* ABI 1.16: endurance - a flight with an end needs no more than the vehicle has above its reserve, a soft
             * rejection override_rejection overrides (docs/architecture/modules/simulation/flight-autonomy.md, 4.18) */
            fsim_command_endurance e;
            fsim_command_options oo;
            fsim_command_result cr;
            fsim_waypoint far[1];
            const fsim_vehicle_state* st;
            uint32_t ranger = 0;
            double options[4] = {0.0, 0.0, 0.0, 0.0};
            spec.name = "cap-ranger";
            spec.type = "jsbsim:c172";
            spec.altitude_msl_m = 1500.0;
            spec.airspeed_ms = 50.0;
            spec.longitude_deg += 0.01;
            CHECK(fsim_world_create_vehicle(world, &spec, &ranger) == FSIM_OK);
            CHECK(fsim_world_step(world, 30) == FSIM_OK);
            st = fsim_vehicle_state_ptr(world, ranger);
            CHECK(st != NULL);
            fsim_waypoint_init(&far[0]);
            far[0].latitude_rad = st->latitude_rad + 3000e3 / 6371000.0; /* 3,000 km north: far beyond its fuel */
            far[0].longitude_rad = st->longitude_rad;
            far[0].altitude_m = 1500.0, far[0].speed = 50.0, far[0].speed_reference = FSIM_SPEED_TRUE_AIRSPEED;
            CHECK(fsim_vehicle_submit_route(world, ranger, options, 4, far, 1, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
            CHECK(strcmp(fsim_reason_name(cr.reason), "insufficient_endurance") == 0 && cr.reserved == 0);
            fsim_command_endurance_init(&e);
            CHECK(e.struct_size == sizeof e && e.energy == 0 && isnan(e.required));
            CHECK(fsim_last_command_endurance(world, &e) == FSIM_OK && e.energy == FSIM_ENERGY_FUEL);
            CHECK(e.required > e.remaining && e.remaining > 0.0 && fabs(e.required_s - 60000.0) < 600.0 && e.remaining_s > 0.0);
            fsim_command_options_init(&oo);
            oo.override_rejection = 1;
            CHECK(fsim_vehicle_submit_route(world, ranger, options, 4, far, 1, &oo, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
            CHECK((cr.flags & FSIM_COMMAND_OVERRIDDEN) != 0);
            CHECK(fsim_last_command_endurance(world, &e) == FSIM_OK && e.energy == FSIM_ENERGY_FUEL && e.required > e.remaining);
            /* a caller built before 1.16 is given what its header has */
            fsim_command_endurance_init(&e);
            e.struct_size = (uint32_t)offsetof(fsim_command_endurance, remaining);
            e.remaining = 77.0;
            CHECK(fsim_last_command_endurance(world, &e) == FSIM_OK && e.energy == FSIM_ENERGY_FUEL && e.remaining == 77.0);
            {
                /* ABI 1.17: the terrain - a path into the ground is refused terrain_conflict, with the place it would meet
                 * it and when (docs/architecture/modules/simulation/flight-autonomy.md, 4.19); the ground is asked for */
                fsim_command_terrain t;
                double hsa[6], lat[2], lon[2], h[2];
                hsa[0] = hsa[1] = hsa[2] = hsa[3] = fsim_hold();
                hsa[4] = -50.0, hsa[5] = FSIM_ALTITUDE_MSL; /* under the flat ground, at sea level */
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_HSA, hsa, 6, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED);
                CHECK(strcmp(fsim_reason_name(cr.reason), "terrain_conflict") == 0);
                fsim_command_terrain_init(&t);
                CHECK(t.struct_size == sizeof t && t.hit == 0 && t.index == -1 && isnan(t.time_s));
                CHECK(fsim_last_command_terrain(world, &t) == FSIM_OK && t.hit == 1 && t.index == -1);
                CHECK(t.altitude_msl_m == -50.0 && t.ground_m == 0.0 && fabs(t.time_s) < 1e-9); /* where it is, at once */
                st = fsim_vehicle_state_ptr(world, ranger);
                CHECK(fabs(t.latitude_rad - st->latitude_rad) < 1e-9 && fabs(t.longitude_rad - st->longitude_rad) < 1e-9);
                hsa[4] = 1200.0;
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_HSA, hsa, 6, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                CHECK(fsim_last_command_terrain(world, &t) == FSIM_OK && t.hit == 0);
                /* the ground: flat, at sea level */
                lat[0] = st->latitude_rad, lon[0] = st->longitude_rad, lat[1] = 0.1, lon[1] = 0.2;
                CHECK(fsim_world_terrain(world, 2, lat, lon, h) == 2 && h[0] == 0.0 && h[1] == 0.0);
                CHECK(fsim_world_terrain(world, 0, NULL, NULL, NULL) == 0);
                CHECK(fsim_world_terrain(world, 1, NULL, lon, h) == FSIM_INVALID_ARGUMENT);
            }
            {
                /* ABI 1.18: the barometric altimeter - its QNH set, what it reads, a barometric altitude flown
                 * (docs/architecture/modules/simulation/flight-autonomy.md, 4.20) */
                fsim_state_data sd;
                double qnh = 0.0, standard = 0.0, hsa[6];
                fsim_state_data_init(&sd);
                CHECK(sd.struct_size == sizeof sd && isnan(sd.indicated_altitude_m));
                CHECK(fsim_vehicle_qnh(world, ranger, &qnh) == FSIM_OK && qnh == 101325.0);
                CHECK(fsim_vehicle_state_data(world, ranger, &sd) == FSIM_OK && sd.kollsman_hpa == 1013.25);
                st = fsim_vehicle_state_ptr(world, ranger);
                CHECK(fabs(sd.indicated_altitude_m - st->altitude_msl_m) < 1.0); /* (its geopotential height: 0.35 m less at 1,500 m) */
                CHECK(sd.static_pressure_pa > 80000.0 && sd.static_pressure_pa < 90000.0 && sd.static_temperature_k > 270.0);
                standard = sd.indicated_altitude_m;
                CHECK(fsim_vehicle_set_qnh(world, ranger, 80000.0) == FSIM_INVALID_ARGUMENT);
                CHECK(fsim_vehicle_set_qnh(world, 99999, 100000.0) == FSIM_INVALID_ARGUMENT);
                CHECK(fsim_vehicle_set_qnh(world, ranger, 100000.0) == FSIM_OK);
                CHECK(fsim_vehicle_qnh(world, ranger, &qnh) == FSIM_OK && qnh == 100000.0);
                CHECK(fsim_vehicle_state_data(world, ranger, &sd) == FSIM_OK && sd.kollsman_hpa == 1000.0);
                CHECK(fabs(standard - sd.indicated_altitude_m - 110.9) < 0.2); /* (1000 hPa is 110.9 m up the standard atmosphere) */
                hsa[0] = hsa[1] = hsa[2] = hsa[3] = fsim_hold();
                hsa[4] = 1400.0, hsa[5] = FSIM_ALTITUDE_BAROMETRIC;
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_HSA, hsa, 6, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                CHECK(fsim_vehicle_state_data(world, 99999, &sd) == FSIM_INVALID_ARGUMENT);
            }
            {
                /* ABI 1.19: the state data's orientation rates, wander angle and wind; reference frames
                 * (docs/architecture/modules/simulation/flight-autonomy.md, 4.21) */
                fsim_state_data sd;
                fsim_frame_spec fs;
                fsim_frame_offset fo;
                uint64_t frame = 0;
                double lat = 0.0, lon = 0.0, alt = 0.0;
                fsim_state_data_init(&sd);
                CHECK(isnan(sd.yaw_rate_rad_s) && isnan(sd.wind_down_ms));
                CHECK(fsim_vehicle_state_data(world, ranger, &sd) == FSIM_OK);
                CHECK(sd.wander_angle_rad == 0.0 && isfinite(sd.yaw_rate_rad_s) && isfinite(sd.roll_acceleration_rad_s2));
                CHECK(sqrt(sd.wind_north_ms * sd.wind_north_ms + sd.wind_east_ms * sd.wind_east_ms + sd.wind_down_ms * sd.wind_down_ms) < 1e-6); /* (calm) */
                /* a caller built before 1.19 is given what its header has */
                fsim_state_data_init(&sd);
                sd.struct_size = (uint32_t)offsetof(fsim_state_data, yaw_rate_rad_s);
                sd.yaw_rate_rad_s = 77.0;
                CHECK(fsim_vehicle_state_data(world, ranger, &sd) == FSIM_OK && sd.yaw_rate_rad_s == 77.0 && isfinite(sd.kollsman_hpa));
                /* a fixed frame: 1 km north round the sphere */
                fsim_frame_spec_init(&fs);
                CHECK(fs.struct_size == sizeof fs && fs.origin == FSIM_FRAME_FIXED);
                fs.latitude_rad = 0.6, fs.longitude_rad = -2.1, fs.altitude_msl_m = 100.0;
                CHECK(fsim_world_create_frame(world, &fs, &frame) == FSIM_OK && frame != 0);
                fsim_frame_offset_init(&fo);
                fo.offsets = FSIM_FRAME_GREAT_CIRCLE, fo.x = 1000.0;
                CHECK(fsim_world_frame_point(world, frame, &fo, NAN, &lat, &lon, &alt) == FSIM_OK);
                CHECK(fabs(lat - (0.6 + 1000.0 / 6371008.8)) < 1e-12 && fabs(lon + 2.1) < 1e-12 && alt == 100.0);
                CHECK(fsim_world_remove_frame(world, frame) == FSIM_OK && fsim_world_remove_frame(world, frame) == FSIM_INVALID_ARGUMENT);
                /* a vehicle's: where it is */
                fs.origin = FSIM_FRAME_VEHICLE, fs.vehicle = ranger;
                CHECK(fsim_world_create_frame(world, &fs, &frame) == FSIM_OK);
                fsim_frame_offset_init(&fo);
                CHECK(fsim_world_frame_point(world, frame, &fo, NAN, &lat, &lon, &alt) == FSIM_OK);
                st = fsim_vehicle_state_ptr(world, ranger);
                CHECK(fabs(lat - st->latitude_rad) < 1e-12 && fabs(lon - st->longitude_rad) < 1e-12 && fabs(alt - st->altitude_msl_m) < 1e-6);
                fo.rotation = 9; /* not one */
                CHECK(fsim_world_frame_point(world, frame, &fo, NAN, &lat, &lon, &alt) == FSIM_INVALID_ARGUMENT);
                fs.vehicle = 99999;
                CHECK(fsim_world_create_frame(world, &fs, &frame) == FSIM_INVALID_ARGUMENT);
            }
            {
                /* ABI 1.20: the magnetic model, and a heading from magnetic north (docs/architecture/modules/simulation/flight-autonomy.md, 4.22) */
                const double pi = 3.14159265358979323846;
                fsim_magnetic_field mf;
                fsim_state_data sd;
                double hsa[8];
                fsim_magnetic_field_init(&mf);
                CHECK(mf.struct_size == sizeof mf && isnan(mf.declination_rad));
                /* the technical report's first test value: 2025.0, at sea level, 80 N 0 E - X 6521.6 nT, D 1.28 deg */
                CHECK(fsim_magnetic_field_at(80.0 * pi / 180.0, 0.0, 0.0, 2025.0, &mf) == FSIM_OK);
                CHECK(fabs(mf.north_nt - 6521.6) < 0.05 && fabs(mf.declination_rad * 180.0 / pi - 1.28) < 0.005);
                CHECK(fsim_magnetic_field_at(2.0, 0.0, 0.0, 2025.0, &mf) == FSIM_INVALID_ARGUMENT); /* (off the Earth) */
                CHECK(fsim_decimal_year(1735689600.0) == 2025.0);
                CHECK(fsim_world_magnetic_year(world) == 2025.0); /* (its clock never set) */
                /* an hsa's eighth field */
                hsa[0] = 0.0, hsa[1] = hsa[2] = hsa[3] = hsa[4] = hsa[5] = hsa[6] = fsim_hold(), hsa[7] = FSIM_DIRECTION_MAGNETIC_NORTH;
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_HSA, hsa, 8, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                hsa[7] = 2.0; /* not one */
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_HSA, hsa, 8, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                      cr.reserved == 8); /* (the field's index plus one) */
                fsim_state_data_init(&sd);
                CHECK(isnan(sd.magnetic_heading_rad) && isnan(sd.declination_rad));
                CHECK(fsim_vehicle_state_data(world, ranger, &sd) == FSIM_OK && isfinite(sd.declination_rad));
                st = fsim_vehicle_state_ptr(world, ranger);
                CHECK(fabs(remainder(sd.magnetic_heading_rad - (st->euler_rad[2] - sd.declination_rad), 2.0 * pi)) < 1e-9);
            }
            {
                /* ABI 1.21: A-GRA's orbit as its schema gives it (docs/architecture/modules/simulation/flight-autonomy.md, 4.23) - a racetrack by two
                   circles, read back complete; one refused naming its field; laps that complete it */
                double pattern[36];
                fsim_batch_command sp2;
                fsim_activity_progress progress;
                int k;
                st = fsim_vehicle_state_ptr(world, ranger);
                for (k = 0; k < 36; ++k) pattern[k] = fsim_hold();
                pattern[0] = FSIM_PATTERN_RACETRACK;
                pattern[1] = st->latitude_rad, pattern[2] = st->longitude_rad + 0.0005; /* the first circle's centre */
                pattern[5] = 900.0;
                pattern[18] = st->latitude_rad + 0.0006, pattern[19] = pattern[2]; /* the second's, about 3.8 km north */
                pattern[20] = 1200.0;
                pattern[17] = 1.0; /* orbits */
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 25, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                memset(&sp2, 0, sizeof sp2);
                sp2.struct_size = sizeof sp2;
                CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp2) == FSIM_OK && sp2.code == FSIM_MODE_PATTERN && sp2.count == 35);
                CHECK(sp2.fields[20] == 1200.0 && sp2.fields[17] == 1.0 && isnan(sp2.fields[7]) && isnan(sp2.fields[8])); /* (the circles give the legs) */
                CHECK(isnan(sp2.fields[26]) && isnan(sp2.fields[27]));
                fsim_activity_progress_init(&progress);
                CHECK(fsim_world_step(world, 2) == FSIM_OK && fsim_activity_get_progress(world, cr.activity, &progress) == FSIM_OK);
                CHECK(progress.segments >= 4 && progress.laps == 0);
                pattern[0] = FSIM_PATTERN_ORBIT; /* an orbit is one circle */
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 25, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                      cr.reserved == 19); /* (the field's index plus one) */
                pattern[0] = FSIM_PATTERN_HOLD, pattern[18] = pattern[19] = pattern[20] = fsim_hold(); /* ABI 1.22: a hold's turn type and entry */
                pattern[26] = FSIM_HOLD_TURN_RELAX, pattern[27] = FSIM_HOLD_ENTRY_ANCHOR;
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 29, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp2) == FSIM_OK && sp2.fields[26] == FSIM_HOLD_TURN_RELAX &&
                      sp2.fields[27] == FSIM_HOLD_ENTRY_ANCHOR);
                pattern[28] = 3.0; /* a context is 0 to 2 */
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 29, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                      cr.reserved == 29);
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 36, NULL, &cr) != FSIM_OK); /* malformed: 35 at most */
                /* ABI 1.23 (4.25): a hover is a rotorcraft's; a pattern's point in a frame, carried with it */
                pattern[28] = fsim_hold();
                for (k = 0; k < 36; ++k) pattern[k] = fsim_hold();
                pattern[0] = FSIM_PATTERN_HOVER;
                CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 13, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                      strcmp(fsim_reason_name(cr.reason), "not_supported") == 0 && cr.reserved == 1);
                {
                    fsim_frame_spec frame;
                    uint64_t id = 0;
                    st = fsim_vehicle_state_ptr(world, ranger);
                    fsim_frame_spec_init(&frame);
                    frame.origin = FSIM_FRAME_FIXED;
                    frame.latitude_rad = st->latitude_rad, frame.longitude_rad = st->longitude_rad, frame.altitude_msl_m = st->altitude_msl_m;
                    CHECK(fsim_world_create_frame(world, &frame, &id) == FSIM_OK && id > 0);
                    pattern[0] = FSIM_PATTERN_ORBIT;
                    pattern[29] = (double)id, pattern[32] = 3000.0; /* 3 km north of its origin */
                    CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 35, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
                    CHECK(fsim_activity_get_setpoint(world, cr.activity, &sp2) == FSIM_OK && sp2.fields[29] == (double)id && sp2.fields[32] == 3000.0);
                    CHECK(fabs(sp2.fields[1] - (st->latitude_rad + 3000.0 / 6378137.0)) < 1e-5); /* (where it is: the frame's point) */
                    pattern[29] = (double)(id + 1000); /* no such frame */
                    CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 35, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                          cr.reserved == 30);
                    pattern[29] = fsim_hold(); /* offsets without their frame */
                    CHECK(fsim_vehicle_submit_mode(world, ranger, FSIM_MODE_PATTERN, pattern, 35, NULL, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_REJECTED &&
                          cr.reserved == 33);
                }
            }
        }
        }
        fsim_world_destroy(world);
    }
    {
        /* ABI 1.49-1.50 (ADR-30): an F-16C's payloads; a Mk 82 released, falling as a weapon, ending at its impact; the radio path */
        fsim_world_options wo;
        fsim_world* world = NULL;
        fsim_vehicle_spec spec;
        fsim_weapon_launch launch;
        fsim_weapon_info info;
        fsim_radio_path_options po;
        fsim_radio_path path;
        fsim_payload_info payload;
        uint32_t jet = 0, bomb = 0, launcher = 0, i;
        int32_t role = -1;
        fsim_world_options_init(&wo);
        wo.name = "c-weapons";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        fsim_vehicle_spec_init(&spec);
        spec.name = "viper";
        spec.type = "jsbsim:f16c";
        spec.altitude_msl_m = 1500.0;
        spec.airspeed_ms = 180.0;
        spec.heading_deg = 90.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &jet) == FSIM_OK);
        CHECK(fsim_vehicle_payload_count(world, jet) == 6);
        fsim_payload_info_init(&payload);
        CHECK(fsim_vehicle_payload(world, jet, 0, &payload) == FSIM_OK && strcmp(payload.designation, "AN/APG-68(V)9") == 0);
        CHECK(fsim_vehicle_role(world, jet, &role, &launcher) == FSIM_OK && role == FSIM_ROLE_AIRCRAFT && launcher == 0);

        fsim_weapon_launch_init(&launch);
        CHECK(strcmp(launch.type, "jsbsim:mk82") == 0);
        launch.offset_body_m[1] = 2.5, launch.offset_body_m[2] = 0.8, launch.ejection_body_ms[2] = 3.0;
        CHECK(fsim_world_launch_weapon(world, 9999, &launch, &bomb) != FSIM_OK && bomb == 0);
        CHECK(fsim_world_launch_weapon(world, jet, &launch, &bomb) == FSIM_OK && bomb != 0);
        CHECK(fsim_vehicle_role(world, bomb, &role, &launcher) == FSIM_OK && role == FSIM_ROLE_WEAPON && launcher == jet);
        CHECK(strcmp(fsim_role_name(role), "weapon") == 0);
        CHECK(fsim_world_weapon_count(world) == 1);
        fsim_weapon_info_init(&info);
        CHECK(fsim_world_weapon(world, 0, &info) == FSIM_OK && info.id == bomb && info.end == FSIM_WEAPON_IN_FLIGHT && info.end_time_s != info.end_time_s);
        CHECK(info.phase == FSIM_WEAPON_UNGUIDED && strcmp(info.seeker, "") == 0 && info.holding == 0);
        CHECK(!info.tracking && !info.supported && isnan(info.miss_m));
        CHECK(strcmp(fsim_weapon_phase_name(FSIM_WEAPON_HOMING), "homing") == 0);
        CHECK(strcmp(fsim_weapon_end_name(FSIM_WEAPON_DETONATED), "detonated") == 0);
        {
            /* A legacy caller stops at target. Appended fields must leave its sentinel intact. */
            fsim_weapon_info legacy;
            memset(&legacy, 0xA5, sizeof legacy);
            legacy.struct_size = (uint32_t)offsetof(fsim_weapon_info, phase);
            CHECK(fsim_world_weapon(world, 0, &legacy) == FSIM_OK && legacy.id == bomb);
            CHECK((uint32_t)legacy.phase == 0xA5A5A5A5u);
        }
        CHECK(fsim_world_weapon(world, 1, &info) != FSIM_OK);

        CHECK(fsim_world_step(world, 30) == FSIM_OK);
        fsim_radio_path_options_init(&po);
        CHECK(po.frequency_hz == 10e9 && po.time_percent == 50.0);
        fsim_radio_path_init(&path);
        CHECK(fsim_world_radio_path(world, jet, bomb, &po, &path) == FSIM_OK && path.slant_range_m > 3.0 && path.mode == 1 &&
              path.elevation_rad[0] < 0.0 && path.total_db > 50.0);
        CHECK(fsim_world_radio_path(world, jet, 9999, NULL, &path) != FSIM_OK);
        {
            /* ABI 1.51 (MS-3): the jet as a radar on the falling bomb sees it - from above and behind, its table's */
            fsim_rcs_query rq;
            fsim_radar_cross_section rcs;
            fsim_rcs_query_init(&rq);
            CHECK(rq.frequency_hz == 9.5e9 && rq.receive_polarization_rad != rq.receive_polarization_rad);
            fsim_radar_cross_section_init(&rcs);
            CHECK(fsim_world_radar_cross_section(world, bomb, jet, &rq, &rcs) == FSIM_OK && rcs.modelled == 1 && rcs.sigma_m2 > 0.0 &&
                  rcs.fluctuation >= 1.0 && rcs.aspect_elevation_rad < 0.0); /* (the bomb below it) */
            CHECK(fsim_world_radar_cross_section(world, bomb, 9999, NULL, &rcs) != FSIM_OK);
        }

        for (i = 0; i < 30 * 40 && fsim_vehicle_state_ptr(world, bomb); ++i) CHECK(fsim_world_step(world, 1) == FSIM_OK);
        CHECK(fsim_vehicle_state_ptr(world, bomb) == NULL);
        CHECK(fsim_world_weapon_count(world) == 1);
        CHECK(fsim_world_weapon(world, 0, &info) == FSIM_OK && info.end == FSIM_WEAPON_IMPACT && strcmp(fsim_weapon_end_name(info.end), "impact") == 0);
        CHECK(info.end_time_s - info.launch_time_s > 15.0 && fabs(info.end_height_m) < 5.0 && info.end_speed_ms > 150.0);
        CHECK(strcmp(info.type, "jsbsim:mk82") == 0 && info.launcher == jet);
        fsim_world_destroy(world);
    }
    {
        /* ABI 1.52 (MS-4): an F-16C's radar searches, refused while off; it detects another head on; its picture */
        fsim_world_options wo;
        fsim_world* world = NULL;
        fsim_vehicle_spec spec;
        fsim_amti_command ac;
        fsim_ms_result mr;
        fsim_radar_status rs;
        fsim_amti_detection det[256];
        fsim_amti_track trk[8];
        uint32_t k, real = 0;
        uint32_t jet = 0, other = 0, count = 0;
        fsim_world_options_init(&wo);
        wo.name = "c-amti";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        fsim_vehicle_spec_init(&spec);
        spec.name = "viper";
        spec.type = "jsbsim:f16c";
        spec.altitude_msl_m = 5000.0;
        spec.airspeed_ms = 200.0;
        spec.heading_deg = 90.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &jet) == FSIM_OK);
        spec.name = "bandit";
        spec.heading_deg = 270.0;
        spec.longitude_deg += 0.34; /* (30 km east) */
        CHECK(fsim_world_create_vehicle(world, &spec, &other) == FSIM_OK);

        fsim_amti_command_init(&ac);
        CHECK(ac.mode == FSIM_AMTI_RANGE_WHILE_SEARCH && ac.bars == 2 && ac.range_scale_m == 150e3);
        fsim_ms_result_init(&mr);
        CHECK(fsim_vehicle_amti_search(world, jet, &ac, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_REJECTED &&
              strcmp(fsim_ms_reason_name(mr.reason), "payload_off") == 0);
        CHECK(fsim_vehicle_payload_state(world, jet, 0, 3 /* operate */, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
        CHECK(fsim_world_step(world, 1) == FSIM_OK);
        ac.azimuth_half_width_rad = 0.5;
        CHECK(fsim_vehicle_amti_search(world, jet, &ac, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED && mr.activity != 0);
        CHECK(fsim_world_step(world, 300) == FSIM_OK);
        fsim_radar_status_init(&rs);
        CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK && rs.searching == 1 && rs.activity == mr.activity && rs.dwells > 0 &&
              rs.frame_period_s > 0.0 && rs.rotodome == 0 && rs.detections > 0);
        CHECK(strcmp(fsim_amti_mode_name(rs.mode), "range_while_search") == 0);
        CHECK(fsim_vehicle_radar_status(world, jet, 1, &rs) != FSIM_OK); /* (its RWR) */
        fsim_amti_detection_init(&det[0]);
        CHECK(fsim_vehicle_amti_detections(world, jet, 0, 0, det, 256, &count) == FSIM_OK && count > 0 && det[0].serial == 0);
        if (count > 1) CHECK(det[1].serial == 1 && det[1].time_s >= det[0].time_s);
        for (k = 0; k < count && k < 256; ++k) { /* (the bandit's; the rest false alarms, truth 0) */
            CHECK(det[k].truth == other || det[k].truth == 0);
            if (det[k].truth == other) {
                CHECK(det[k].range_m > 15e3 && det[k].range_m < 31e3 && det[k].range_rate_ms < 0.0);
                ++real;
            }
        }
        CHECK(real > 0);
        /* ABI 1.53 (MS-5): its track on the bandit */
        CHECK(rs.false_alarms <= rs.detections);
        fsim_amti_track_init(&trk[0]);
        CHECK(fsim_vehicle_amti_tracks(world, jet, 0, trk, 8, &count) == FSIM_OK && count >= 1);
        for (k = 0, real = 0; k < count && k < 8; ++k)
            if (trk[k].truth == other) {
                CHECK(trk[k].updates >= 3 && trk[k].range_m > 15e3 && trk[k].range_m < 31e3 && trk[k].range_rate_ms < -300.0 &&
                      trk[k].position_sigma_m > 0.0 && trk[k].covariance_ecef[0] > 0.0);
                ++real;
            }
        CHECK(real == 1);
        CHECK(fsim_vehicle_amti_detections(world, jet, 0, rs.detections, det, 4, &count) == FSIM_OK && count == 0);
        CHECK(rs.signal_level == 0);
        /* ABI 1.55 (MS-6), extended by SIM-M01: signal receiver detections and high-PRF velocity-search admission. */
        ac.signal_level = 1;
        CHECK(fsim_vehicle_amti_search(world, jet, &ac, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED && mr.activity != 0);
        {
            const uint64_t before = rs.detections;
            CHECK(fsim_world_step(world, 300) == FSIM_OK);
            CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK && rs.searching == 1 && rs.signal_level == 1);
            CHECK(fsim_vehicle_amti_detections(world, jet, 0, before, det, 256, &count) == FSIM_OK && count > 0);
            for (k = 0, real = 0; k < count && k < 256; ++k)
                if (det[k].truth == other && det[k].range_m > 15e3 && det[k].range_m < 31e3 && det[k].range_rate_ms < 0.0) ++real;
            CHECK(real > 0);
        }
        ac.mode = FSIM_AMTI_VELOCITY_SEARCH;
        CHECK(fsim_vehicle_amti_search(world, jet, &ac, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
        CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK);
        CHECK(rs.signal_level == 1 && rs.mode == FSIM_AMTI_VELOCITY_SEARCH);
        CHECK(fsim_ms_activity_cancel(world, rs.activity, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_CANCELED);
        CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK && rs.searching == 0 && rs.activity == 0);
        /* ABI 1.70 (MS-4b): its engagement modes - a track it holds followed alone and lit; a track it does not hold
           refused; a caller's command from before them a volume's search; an air-combat acquisition's command */
        {
            fsim_amti_command tc, old;
            uint64_t tid = 0;
            CHECK(fsim_vehicle_amti_tracks(world, jet, 0, trk, 8, &count) == FSIM_OK);
            for (k = 0; k < count && k < 8; ++k)
                if (trk[k].truth == other) tid = trk[k].id;
            CHECK(tid != 0);
            fsim_amti_command_init(&tc);
            CHECK(tc.struct_size == sizeof tc && tc.task == FSIM_AMTI_VOLUME && tc.track == 0 && tc.illuminate == 0 &&
                  isnan(tc.elevation_half_width_rad));
            tc.task = FSIM_AMTI_TRACK, tc.mode = FSIM_AMTI_SINGLE_TARGET_TRACK, tc.track = tid + 1000;
            CHECK(fsim_vehicle_amti_search(world, jet, &tc, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_ms_reason_name(mr.reason), "unknown_track") == 0);
            tc.track = tid, tc.illuminate = 1;
            CHECK(fsim_vehicle_amti_search(world, jet, &tc, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED && mr.activity != 0);
            CHECK(fsim_world_step(world, 60) == FSIM_OK);
            fsim_radar_status_init(&rs);
            CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK && rs.searching == 1 && rs.activity == mr.activity &&
                  rs.mode == FSIM_AMTI_SINGLE_TARGET_TRACK && rs.task == FSIM_AMTI_TRACK && rs.designated_track == tid &&
                  rs.illuminating == 1 && rs.acquiring == 0 && rs.track_memory_s == 3.0 && rs.bars == 1);
            CHECK(strcmp(fsim_amti_mode_name(rs.mode), "single_target_track") == 0 && strcmp(fsim_amti_task_name(rs.task), "track") == 0);
            CHECK(strcmp(fsim_amti_task_name(FSIM_AMTI_CUED), "cued") == 0 && strcmp(fsim_amti_task_name(9), "") == 0);
            {
                /* a caller built before them writes none: its status as it was, to the size it gives */
                fsim_radar_status before;
                memset(&before, 0, sizeof before);
                before.struct_size = (uint32_t)offsetof(fsim_radar_status, task);
                before.designated_track = 5;
                CHECK(fsim_vehicle_radar_status(world, jet, 0, &before) == FSIM_OK && before.mode == FSIM_AMTI_SINGLE_TARGET_TRACK &&
                      before.designated_track == 5);
            }
            old = tc; /* (its struct ends before the task: what lies past it is not read) */
            old.struct_size = (uint32_t)offsetof(fsim_amti_command, reserved);
            old.mode = FSIM_AMTI_RANGE_WHILE_SEARCH;
            CHECK(fsim_vehicle_amti_search(world, jet, &old, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK && rs.searching == 1 && rs.task == FSIM_AMTI_VOLUME &&
                  rs.mode == FSIM_AMTI_RANGE_WHILE_SEARCH && rs.designated_track == 0 && rs.illuminating == 0);
            fsim_amti_command_init(&tc);
            tc.payload = 0;
            CHECK(fsim_amti_command_acm(&tc, FSIM_ACM_VERTICAL_SCAN) == FSIM_OK && tc.task == FSIM_AMTI_CUED && tc.range_scale_m == 18520.0 &&
                  tc.elevation_half_width_rad > 0.5 && tc.elevation_centre_rad > 0.3 && tc.struct_size == sizeof tc);
            CHECK(fsim_amti_command_acm(&tc, 7) == FSIM_INVALID_ARGUMENT);
            CHECK(fsim_amti_command_acm(&tc, FSIM_ACM_BORESIGHT) == FSIM_OK && isnan(tc.elevation_half_width_rad) && tc.bars == 1);
            /* (the bandit is beyond the acquisition's 10 nmi: it searches, and has nothing yet) */
            CHECK(fsim_vehicle_amti_search(world, jet, &tc, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 30) == FSIM_OK);
            CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK && rs.searching == 1 && rs.task == FSIM_AMTI_CUED &&
                  rs.designated_track == 0 && rs.illuminating == 0);
            CHECK(fsim_ms_activity_cancel(world, rs.activity, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_CANCELED);
            CHECK(fsim_vehicle_radar_status(world, jet, 0, &rs) == FSIM_OK && rs.searching == 0);
        }
        /* ABI 1.56 (MS-7a): its stores - empty, then its loadout; a strike asking for consent, given; an emergency jettison */
        {
            const uint32_t stations = 4; /* (the F-16C's fit: radar, rwr, cmds, gun, stations, ews) */
            fsim_store_info si;
            fsim_strike_command sc;
            fsim_jettison_command jc;
            fsim_strike_status ss;
            fsim_weapon_info wi;
            int32_t reason = -1;
            uint32_t weapons[4], n, before = fsim_world_weapon_count(world);
            CHECK(fsim_vehicle_store_count(world, jet) == 0);
            CHECK(fsim_vehicle_load_store(world, jet, stations, 1, "mk82", 1, &reason) == FSIM_OK &&
                  strcmp(fsim_ms_reason_name(reason), "station_cannot_take") == 0);
            CHECK(fsim_vehicle_load_loadout(world, jet, "mk82 x4", &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_vehicle_store_count(world, jet) == 4);
            fsim_store_info_init(&si);
            CHECK(fsim_vehicle_store(world, jet, 0, &si) == FSIM_OK && si.station == 3 && strcmp(si.store, "mk82") == 0 &&
                  strcmp(si.carriage, "ejector") == 0 && si.flyable == 1 && si.status == FSIM_STORE_LOADED && si.mass_kg > 200.0);
            fsim_strike_command_init(&sc);
            sc.payload = stations, sc.store = "mk82", sc.quantity = 1;
            CHECK(fsim_vehicle_strike(world, jet, &sc, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_REJECTED &&
                  strcmp(fsim_ms_reason_name(mr.reason), "payload_off") == 0);
            CHECK(fsim_vehicle_payload_state(world, jet, stations, FSIM_PAYLOAD_OPERATE, NULL, &mr) == FSIM_OK);
            CHECK(fsim_world_step(world, 2) == FSIM_OK);
            CHECK(fsim_vehicle_strike(world, jet, &sc, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 10) == FSIM_OK);
            fsim_strike_status_init(&ss);
            CHECK(fsim_strike_status_get(world, mr.activity, &ss, NULL, 0, NULL, 0) == FSIM_OK && ss.phase == FSIM_STRIKE_AWAITING_CONSENT &&
                  ss.store_count == 1 && ss.weapon_count == 0);
            CHECK(fsim_strike_consent(world, mr.activity, 1, &reason) == FSIM_OK && reason == 0);
            CHECK(fsim_world_step(world, 10) == FSIM_OK);
            CHECK(fsim_strike_status_get(world, mr.activity, &ss, NULL, 0, weapons, 4) == FSIM_OK && ss.weapon_count == 1);
            CHECK(strcmp(fsim_strike_phase_name(ss.phase), "done") == 0);
            n = fsim_world_weapon_count(world);
            CHECK(n == before + 1);
            fsim_weapon_info_init(&wi);
            CHECK(fsim_world_weapon(world, 0, &wi) == FSIM_OK && wi.id == weapons[0] && strcmp(wi.store, "mk82") == 0 && wi.station == 3 &&
                  wi.jettisoned == 0 && wi.activity == mr.activity);
            fsim_jettison_command_init(&jc);
            jc.payload = stations, jc.emergency = 1;
            CHECK(fsim_vehicle_jettison(world, jet, &jc, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
            CHECK(fsim_world_step(world, 4) == FSIM_OK);
            CHECK(fsim_vehicle_store(world, jet, 3, &si) == FSIM_OK && si.status == FSIM_STORE_JETTISONED && si.weapon != 0);
            CHECK(strcmp(fsim_store_status_name(si.status), "jettisoned") == 0);
            CHECK(fsim_vehicle_mass_kg(world, jet) > 5000.0);
        }
        fsim_world_destroy(world);
    }
    /* ABI 1.57 (ADR-31): an agent's handle - its own vehicle's calls alone, as itself */
    {
        fsim_world_options wo;
        fsim_vehicle_spec spec;
        fsim_world* world = NULL;
        fsim_world* agent = NULL;
        fsim_command_options co;
        fsim_command_result cr;
        fsim_activity_id act = 0;
        double f[16];
        uint32_t a = 0, b = 0, vehicle = 0, controller = 0, fields, k, spare = 0;
        const char* name = NULL;
        fsim_world_options_init(&wo);
        wo.name = "c-agent";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);
        fsim_vehicle_spec_init(&spec);
        spec.name = "blue";
        spec.type = "jsbsim:f16c";
        spec.altitude_msl_m = 6000.0;
        spec.airspeed_ms = 230.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &a) == FSIM_OK);
        spec.name = "red";
        spec.longitude_deg += 0.2;
        CHECK(fsim_world_create_vehicle(world, &spec, &b) == FSIM_OK);
        CHECK(fsim_agent_identity(world, NULL, NULL, NULL) == 0);
        CHECK(fsim_agent_create(world, 999, "nobody", &agent) == FSIM_INVALID_ARGUMENT && agent == NULL);
        CHECK(fsim_agent_create(world, a, "blue-1", &agent) == FSIM_OK && agent != NULL);
        CHECK(fsim_agent_identity(agent, &vehicle, &controller, &name) == 1 && vehicle == a && controller > 0x40000000u &&
              strcmp(name, "blue-1") == 0);
        /* the range's and the referee's calls are refused */
        CHECK(fsim_world_step(agent, 1) == FSIM_NOT_ALLOWED && strstr(fsim_last_error(), "not an agent's call") != NULL);
        CHECK(fsim_world_create_vehicle(agent, &spec, &spare) == FSIM_NOT_ALLOWED);
        CHECK(fsim_agent_create(agent, a, "again", &agent) == FSIM_NOT_ALLOWED);
        CHECK(fsim_vehicle_state_ptr(agent, a) == NULL);
        CHECK(fsim_vehicle_sensed_ptr(agent, a) == NULL);
        CHECK(fsim_world_vehicle_count(agent) == 0);
        /* its own vehicle alone */
        CHECK(strcmp(fsim_vehicle_name(agent, a), "blue") == 0);
        CHECK(strcmp(fsim_vehicle_name(agent, b), "") == 0);
        fields = fsim_mode_field_count(FSIM_MODE_HSA);
        for (k = 0; k < fields && k < 16; ++k) f[k] = fsim_hold();
        f[0] = 0.5;
        fsim_command_options_init(&co);
        CHECK(fsim_vehicle_submit_mode(agent, b, FSIM_MODE_HSA, f, fields, &co, &cr) == FSIM_NOT_ALLOWED);
        CHECK(fsim_vehicle_submit_mode(agent, a, FSIM_MODE_HSA, f, fields, &co, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_ACCEPTED);
        act = cr.activity;
        /* as itself: another source or controller refused */
        co.source = FSIM_SOURCE_OVERRIDE;
        CHECK(fsim_vehicle_submit_mode(agent, a, FSIM_MODE_HSA, f, fields, &co, &cr) == FSIM_NOT_ALLOWED);
        CHECK(fsim_activity_cancel_by(agent, act, FSIM_SOURCE_POLICY, 7, &cr) == FSIM_NOT_ALLOWED);
        CHECK(fsim_activity_cancel_by(agent, act, FSIM_SOURCE_OVERRIDE, 0, &cr) == FSIM_NOT_ALLOWED);
        CHECK(fsim_activity_cancel(agent, act, &cr) == FSIM_OK && cr.status == FSIM_COMMAND_CANCELED);
        /* AB-2c: mission data - the range's handle writes the common, an agent's its own; it reads both, others none */
        {
            fsim_op_zone z, back;
            int32_t zr = -1;
            fsim_op_zone_init(&z);
            z.op_zone_id = 7;
            z.shape = FSIM_ZONE_ELLIPSE;
            z.latitude_rad = 0.7, z.longitude_rad = 0.001, z.semi_major_m = z.semi_minor_m = 1000.0;
            CHECK(fsim_world_set_op_zone(world, &z, &zr) == FSIM_OK && zr == 0);
            z.op_zone_id = 8;
            z.semi_major_m = z.semi_minor_m = 500.0;
            CHECK(fsim_world_set_op_zone(agent, &z, &zr) == FSIM_OK && zr == 0);
            CHECK(fsim_world_op_zone_count(world) == 1);
            CHECK(fsim_world_op_zone_count(agent) == 2);
            fsim_op_zone_init(&back);
            CHECK(fsim_world_get_op_zone(agent, 8, &back) == FSIM_OK && back.semi_major_m == 500.0);
            CHECK(fsim_world_get_op_zone(world, 8, &back) != FSIM_OK); /* (the agent's own: not the range's common) */
            CHECK(fsim_world_remove_op_zone(agent, 7) != FSIM_OK);     /* (the common: not the agent's to remove) */
            CHECK(fsim_world_remove_op_zone(agent, 8) == FSIM_OK);
        }
        /* AB-2d: the audit - each call the agent's handle made, and those refused it */
        {
            fsim_agent_audit au;
            fsim_audit_call calls[64];
            uint32_t k2, submits = 0, refused = 0;
            fsim_agent_audit_init(&au);
            CHECK(fsim_world_agent_count(world) == 1);
            CHECK(fsim_world_agent_count(agent) == 0); /* (the referee's, not an agent's) */
            CHECK(fsim_world_agent_audit(world, 0, &au, calls, 64) == FSIM_OK && au.vehicle == a && strcmp(au.name, "blue-1") == 0);
            for (k2 = 0; k2 < au.call_count && k2 < 64; ++k2)
                if (strcmp(calls[k2].call, "fsim_vehicle_submit_mode") == 0) submits = (uint32_t)calls[k2].calls, refused = (uint32_t)calls[k2].refused;
            CHECK(submits == 3 && refused == 2); /* (one on another vehicle, one claiming the override's source) */
        }
        /* ABI 1.61 (AB-4): systems, nets and the DMS - an agent sends as its own system, reads its own inbox */
        {
            fsim_net_spec ns;
            fsim_c2_node_spec cs;
            fsim_world* red = NULL;
            fsim_world* c2agent = NULL;
            uint32_t net = 0, node = 0, sys = 0, dest = 0, got = 0, step;
            uint64_t msg = 0;
            int32_t reason = -1, delivery = -1;
            fsim_dms_received rx;
            fsim_dms_transmission tx;
            fsim_net_stats st;
            const fsim_vehicle_state* at = fsim_vehicle_state_ptr(world, a);
            memset(&rx, 0, sizeof rx);
            fsim_net_spec_init(&ns);
            ns.name = "l16";
            CHECK(ns.range_m > 500000.0 && ns.line_of_sight == 1 && ns.max_payload_bytes > 0);
            CHECK(fsim_world_create_net(agent, &ns, &net) == FSIM_NOT_ALLOWED);
            CHECK(fsim_world_create_net(world, &ns, &net) == FSIM_OK && net == 1);
            fsim_c2_node_spec_init(&cs);
            cs.name = "c2";
            cs.latitude_rad = at->latitude_rad + 0.002;
            cs.longitude_rad = at->longitude_rad;
            cs.altitude_msl_m = 100.0;
            CHECK(fsim_world_create_c2_node(world, &cs, &node) == FSIM_OK && node > 0x60000000u);
            CHECK(fsim_world_assign_system(world, a, 0x2001, "AF-1", &sys) == FSIM_OK && sys == 0x2001);
            CHECK(fsim_world_join_net(world, a, net) == FSIM_OK && fsim_world_join_net(world, b, net) == FSIM_OK &&
                  fsim_world_join_net(world, node, net) == FSIM_OK);
            CHECK(fsim_agent_create(world, b, "blue-2", &red) == FSIM_OK);
            CHECK(fsim_agent_create(world, node, "c2", &c2agent) == FSIM_OK);
            CHECK(fsim_dms_system(agent, a) == 0x2001);
            CHECK(fsim_dms_system(agent, b) == 0); /* (another's: refused) */
            CHECK(fsim_dms_net_count(agent, a) == 1);
            CHECK(fsim_dms_send(agent, a, FSIM_TOPIC_POSITION_REPORT, "x", 1, NULL, 0, &msg, &reason) == FSIM_ERROR &&
                  reason == FSIM_DMS_RESERVED_TOPIC);
            CHECK(fsim_dms_send(agent, b, 1001, "x", 1, NULL, 0, &msg, &reason) == FSIM_NOT_ALLOWED); /* (as another system) */
            CHECK(fsim_comm_send(agent, a, b, 1, 1, "x", 1) == FSIM_NOT_ALLOWED);                   /* (the range's fabric) */
            dest = fsim_dms_system(c2agent, node);
            CHECK(dest != 0 && dest != node);
            CHECK(fsim_dms_send(agent, a, 1001, "hello", 5, &dest, 1, &msg, &reason) == FSIM_OK && msg != 0 && reason == FSIM_DMS_OK);
            for (step = 0; step < 15 && !got; ++step) {
                CHECK(fsim_world_step(world, 1) == FSIM_OK);
                if (fsim_dms_inbox_count(c2agent, node) == 1 && fsim_dms_inbox_get(c2agent, node, 0, &rx) == FSIM_OK) got = 1;
                CHECK(fsim_dms_inbox_count(red, b) == 0); /* (sent to the C2 node alone) */
            }
            CHECK(got && rx.source == 0x2001 && rx.topic == 1001 && rx.net == net && rx.length == 5 && memcmp(rx.bytes, "hello", 5) == 0);
            CHECK(fsim_world_step(world, 2) == FSIM_OK && fsim_dms_inbox_count(c2agent, node) == 1); /* (it waits until taken) */
            CHECK(fsim_dms_inbox_take(agent, node, 1) == FSIM_NOT_ALLOWED);
            CHECK(fsim_dms_inbox_take(c2agent, node, 1) == FSIM_OK && fsim_dms_inbox_count(c2agent, node) == 0);
            CHECK(fsim_dms_transmission_status(agent, a, msg, &tx) == FSIM_OK && tx.destination_count == 1 && !tx.published);
            CHECK(fsim_dms_transmission_destination(agent, a, msg, 0, &sys, &delivery) == FSIM_OK && sys == dest &&
                  delivery == FSIM_DELIVERY_DELIVERED);
            CHECK(fsim_world_system_entity(world, 0x2001) == a && fsim_world_entity_system(world, node) == dest);
            CHECK(fsim_world_system_entity(agent, 0x2001) == 0); /* (the referee's) */
            CHECK(fsim_world_net_count(world) == 1);
            CHECK(fsim_world_net_stats(world, net, &st) == FSIM_OK && st.delivered == 1 && st.transmissions >= 1);
            CHECK(fsim_world_net_stats(agent, net, &st) == FSIM_NOT_ALLOWED);
            /* ABI 1.62 (AB-4b): the native types, by the MA core from the platform's reports; the picture */
            {
                fsim_dissemination_plan plan;
                fsim_peer_report peer;
                fsim_link_track lt;
                uint64_t first = 0;
                uint32_t sent = 0, target = 99, k3, heard = 0;
                fsim_dissemination_plan_init(&plan);
                CHECK(plan.peer_timeout_s > 0.0 && plan.track_timeout_s > 0.0 && plan.position_period_s == 0.0);
                plan.position_period_s = 0.5;
                plan.status_period_s = 0.5;
                CHECK(fsim_world_set_dissemination(agent, a, &plan) == FSIM_NOT_ALLOWED);
                CHECK(fsim_world_set_dissemination(world, a, &plan) == FSIM_OK);
                CHECK(fsim_dms_publish(red, b, FSIM_TOPIC_POSITION_REPORT, 0, NULL, 0, &first, &sent, &reason) == FSIM_OK && sent == 1);
                CHECK(fsim_dms_publish(red, b, 1001, 0, NULL, 0, &first, &sent, &reason) == FSIM_ERROR); /* (not a native type) */
                CHECK(fsim_dms_publish(red, b, FSIM_TOPIC_ENTITY, 0xFFFF, NULL, 0, &first, &sent, &reason) == FSIM_OK && sent == 0); /* (no tracks) */
                CHECK(fsim_dms_publish(red, a, FSIM_TOPIC_POSITION_REPORT, 0, NULL, 0, &first, &sent, &reason) == FSIM_NOT_ALLOWED);
                for (k3 = 0; k3 < 45 && !heard; ++k3) {
                    CHECK(fsim_world_step(world, 1) == FSIM_OK);
                    heard = fsim_dms_peer_count(c2agent, node) == 2;
                }
                CHECK(heard);
                CHECK(fsim_world_step(world, 10) == FSIM_OK); /* (the position report follows the heartbeat on the sender's share) */
                fsim_peer_report_init(&peer);
                for (k3 = 0; k3 < fsim_dms_peer_count(c2agent, node); ++k3)
                    if (fsim_dms_peer_get(c2agent, node, k3, &peer) == FSIM_OK && peer.system == 0x2001) break;
                CHECK(peer.system == 0x2001 && peer.has_position && strcmp(peer.tail_number, "AF-1") == 0);
                CHECK(fabs(peer.altitude_msl_m - fsim_vehicle_state_ptr(world, a)->altitude_msl_m) < 200.0);
                CHECK(fsim_dms_peer_count(agent, b) == 0); /* (another's picture: refused) */
                CHECK(fsim_dms_link_track_count(c2agent, node) == 0);
                fsim_link_track_init(&lt);
                CHECK(fsim_dms_link_track_get(c2agent, node, 0, &lt) == FSIM_INVALID_ARGUMENT);
                CHECK(fsim_vehicle_designate_link(agent, a, 0x2002, 0, 7, &target) == FSIM_OK && target == 0);
                CHECK(fsim_vehicle_designation_source(agent, a, 0x80000001u) == 0);
                CHECK(fsim_world_link_track_truth(world, 0x2001, 0, 7) == 0 && fsim_world_link_track_truth(agent, 0x2001, 0, 7) == 0);
            }
            /* ABI 1.63 (AB-5a): C2 authority - a role declared, a direct command flown as C2's and held against the agent */
            {
                fsim_rbac_role role;
                fsim_c2_authority au;
                fsim_c2_status cs;
                fsim_command_options mo;
                fsim_command_result mr;
                uint64_t order = 0, act2 = 0, cmd = 0;
                uint32_t k4, sys2 = 0, rid = 0, ma = 0x2001, answered = 0;
                const double hsa[6] = {3.14159265358979, fsim_hold(), 230.0, fsim_hold(), 6500.0, fsim_hold()};
                const double north[6] = {0.0, fsim_hold(), 230.0, fsim_hold(), 6000.0, fsim_hold()};
                CHECK(fsim_world_rbac_role_count(world, a) == 5);
                CHECK(fsim_world_rbac_role(world, a, 1, &role) == FSIM_OK && role.id == 2 && strcmp(role.name, "QB") == 0 && role.approves_strikes);
                CHECK(fsim_world_rbac_role_count(agent, a) == 0); /* (the range's) */
                CHECK(fsim_c2_declare_role(c2agent, node, 2, "CRC", NULL, 0, &reason) == FSIM_OK);
                CHECK(fsim_c2_declare_role(agent, node, 2, "CRC", NULL, 0, &reason) == FSIM_NOT_ALLOWED); /* (as another system) */
                CHECK(fsim_world_step(world, 10) == FSIM_OK);
                CHECK(fsim_c2_command_hsa(c2agent, node, ma, hsa, &order, &reason) == FSIM_OK && order != 0);
                for (k4 = 0; k4 < 60 && !answered; ++k4) {
                    uint32_t i4;
                    CHECK(fsim_world_step(world, 1) == FSIM_OK);
                    for (i4 = 0; i4 < fsim_c2_command_status_count(c2agent, node); ++i4) {
                        fsim_c2_status_init(&cs);
                        if (fsim_c2_command_status_get(c2agent, node, i4, &cs) == FSIM_OK && cs.command_id == order && cs.topic == FSIM_TOPIC_FLIGHT_COMMAND)
                            answered = 1;
                    }
                }
                CHECK(answered && cs.state == FSIM_C2_ACCEPTED && cs.from == 0x2001 && cs.activity != 0);
                fsim_c2_authority_init(&au);
                CHECK(fsim_agent_authority(agent, a, &au) == FSIM_OK && au.operator_count == 1 && au.command_count == 1);
                CHECK(fsim_agent_authority_operator(agent, a, 0, &sys2, &rid) == FSIM_OK && rid == 2 && strcmp(fsim_agent_role_name(agent, a, rid), "QB") == 0);
                CHECK(fsim_agent_authority_command(agent, a, 0, &act2, &sys2, &cmd) == FSIM_OK && act2 == cs.activity && cmd == order);
                fsim_command_options_init(&mo);
                CHECK(fsim_vehicle_submit_mode(agent, a, FSIM_MODE_HSA, north, 6, &mo, &mr) == FSIM_OK);
                CHECK(mr.status == FSIM_COMMAND_REJECTED && strcmp(fsim_reason_name(mr.reason), "authority_held") == 0 && mr.other == act2);
                CHECK(fsim_c2_cancel_command(c2agent, node, ma, order, &reason) == FSIM_OK);
                CHECK(fsim_world_step(world, 30) == FSIM_OK);
                CHECK(fsim_agent_authority(agent, a, &au) == FSIM_OK && au.command_count == 0);
                CHECK(fsim_vehicle_submit_mode(agent, a, FSIM_MODE_HSA, north, 6, &mo, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
                /* ABI 1.64 (AB-5b): a task decided by the agent, an override in force, the strike policy */
                {
                    fsim_c2_task task, got2;
                    uint64_t tid = 0, oid = 0;
                    uint32_t from2 = 0;
                    int32_t kind2 = -1;
                    double value2 = 0.0, expiry2 = 0.0;
                    fsim_c2_task_init(&task);
                    task.type = FSIM_C2_TASK_PATROL;
                    strcpy(task.text, "CAP");
                    CHECK(fsim_c2_send_task(c2agent, node, ma, &task, &tid, &reason) == FSIM_OK && tid != 0);
                    CHECK(fsim_c2_set_override(c2agent, node, ma, FSIM_OVERRIDE_ALTITUDE, 0, 7000.0, fsim_hold(), &oid, &reason) == FSIM_OK);
                    CHECK(fsim_world_step(world, 15) == FSIM_OK);
                    CHECK(fsim_agent_c2_task_count(agent, a) == 1);
                    fsim_c2_task_init(&got2);
                    CHECK(fsim_agent_c2_task_get(agent, a, 0, &got2) == FSIM_OK && got2.task_id == tid && got2.state == FSIM_C2_TASK_RECEIVED &&
                          strcmp(got2.text, "CAP") == 0);
                    CHECK(fsim_agent_answer_task(agent, a, got2.from, tid, FSIM_C2_TASK_ACCEPTED, 0, fsim_hold()) == FSIM_OK);
                    CHECK(fsim_agent_answer_task(agent, a, got2.from, tid, FSIM_C2_TASK_REJECTED, 0, fsim_hold()) != FSIM_OK); /* (decided) */
                    CHECK(fsim_agent_override_count(agent, a) == 1);
                    CHECK(fsim_agent_override_get(agent, a, 0, &from2, &kind2, &value2, &expiry2) == FSIM_OK && kind2 == FSIM_OVERRIDE_ALTITUDE &&
                          value2 == 7000.0 && from2 == got2.from);
                    CHECK(fsim_world_strike_policy(world, a) == FSIM_STRIKE_REQUIRES_APPROVAL);
                    CHECK(fsim_world_set_strike_policy(world, a, FSIM_STRIKE_AUTO_APPROVE) == FSIM_OK && fsim_world_strike_policy(world, a) == FSIM_STRIKE_AUTO_APPROVE);
                    CHECK(fsim_world_set_strike_policy(agent, a, FSIM_STRIKE_AUTO_APPROVE) == FSIM_NOT_ALLOWED);
                    CHECK(fsim_c2_consent_count(c2agent, node) == 0);
                }
                /* ABI 1.65 (AB-5c): the lost-communication contingency set; a team formed, its member list read */
                {
                    uint64_t lid = 0, pid = 0;
                    uint32_t members2[2], m0 = 0;
                    fsim_c2_authority au2;
                    members2[0] = 0x2001, members2[1] = fsim_dms_system(red, b);
                    CHECK(fsim_c2_set_lost_comms(c2agent, node, ma, 30.0, 0, &lid, &reason) == FSIM_OK && lid != 0);
                    CHECK(fsim_c2_form_package(c2agent, node, 5, 0x2001, members2, 2, &pid, &reason) == FSIM_OK && pid != 0);
                    CHECK(fsim_world_step(world, 15) == FSIM_OK);
                    fsim_c2_authority_init(&au2);
                    CHECK(fsim_agent_authority(agent, a, &au2) == FSIM_OK && au2.lost_comms_set && au2.lost_comms_threshold_s == 30.0 && !au2.lost);
                    CHECK(au2.package_id == 5 && au2.package_leader == 0x2001 && au2.member_count == 2);
                    CHECK(fsim_agent_package_member(agent, a, 1, &m0) == FSIM_OK && m0 == members2[1]);
                    CHECK(fsim_c2_dissolve_package(c2agent, node, 5, members2, 2, &pid, &reason) == FSIM_OK);
                }
            }
            fsim_world_destroy(red);
            fsim_world_destroy(c2agent);
        }
        fsim_world_destroy(agent);
        CHECK(fsim_world_step(world, 1) == FSIM_OK); /* (the world goes on without it) */
        /* AB-2d: the sealed run - the old handle answers nothing; the range goes on through the one the seal gave */
        {
            fsim_world* range = NULL;
            CHECK(fsim_world_seal(world, &range) == FSIM_OK && range != NULL);
            CHECK(fsim_world_step(world, 1) == FSIM_NOT_ALLOWED && strstr(fsim_last_error(), "sealed") != NULL);
            CHECK(fsim_vehicle_state_ptr(world, a) == NULL);
            CHECK(fsim_world_time(world) != fsim_world_time(world)); /* (NaN: refused) */
            CHECK(fsim_world_step(range, 1) == FSIM_OK);
            CHECK(fsim_vehicle_state_ptr(range, a) != NULL);
            CHECK(fsim_world_seal(world, &range) == FSIM_NOT_ALLOWED);
            fsim_world_destroy(range);
        }
        fsim_world_destroy(world);
    }
    /* ABI 1.78: DRFM deceptive electronic-attack struct layout, all refusal paths, Agent scope & radar false targets */
    {
        typedef char fsim_drfm_size_ok[(sizeof(fsim_ea_deception_command) == 144) ? 1 : -1];
        typedef char fsim_drfm_off_ver[(offsetof(fsim_ea_deception_command, version) == 4) ? 1 : -1];
        typedef char fsim_drfm_off_pay[(offsetof(fsim_ea_deception_command, payload) == 8) ? 1 : -1];
        typedef char fsim_drfm_off_mod[(offsetof(fsim_ea_deception_command, mode) == 12) ? 1 : -1];
        typedef char fsim_drfm_off_cnt[(offsetof(fsim_ea_deception_command, contact) == 16) ? 1 : -1];
        typedef char fsim_drfm_off_ftc[(offsetof(fsim_ea_deception_command, false_target_count) == 24) ? 1 : -1];
        typedef char fsim_drfm_off_res[(offsetof(fsim_ea_deception_command, reserved) == 28) ? 1 : -1];
        typedef char fsim_drfm_off_az[(offsetof(fsim_ea_deception_command, azimuth_centre_rad) == 32) ? 1 : -1];
        typedef char fsim_drfm_off_rcs[(offsetof(fsim_ea_deception_command, false_target_rcs_m2) == 136) ? 1 : -1];
        (void)sizeof(fsim_drfm_size_ok);
        (void)sizeof(fsim_drfm_off_ver);
        (void)sizeof(fsim_drfm_off_pay);
        (void)sizeof(fsim_drfm_off_mod);
        (void)sizeof(fsim_drfm_off_cnt);
        (void)sizeof(fsim_drfm_off_ftc);
        (void)sizeof(fsim_drfm_off_res);
        (void)sizeof(fsim_drfm_off_az);
        (void)sizeof(fsim_drfm_off_rcs);

        fsim_world_options wo;
        fsim_world* world = NULL;
        fsim_world* growler_agent = NULL;
        fsim_world* viper_agent = NULL;
        fsim_vehicle_spec spec;
        uint32_t growler = 0, viper = 0, jammer_idx = 0, radar_idx = 0, pcount = 0, pi = 0;
        fsim_payload_info pinfo;
        fsim_ea_deception_command dc, bad;
        fsim_amti_command ac;
        fsim_amti_track trks[16];
        fsim_ms_result mr;
        uint32_t tcount = 0, ti = 0;

        CHECK(strcmp(fsim_ea_deception_mode_name(FSIM_EA_DECEPTION_NOISE), "noise") == 0);
        CHECK(strcmp(fsim_ea_deception_mode_name(FSIM_EA_DECEPTION_RGPO), "rgpo") == 0);
        CHECK(strcmp(fsim_ea_deception_mode_name(FSIM_EA_DECEPTION_VGPO), "vgpo") == 0);
        CHECK(strcmp(fsim_ea_deception_mode_name(FSIM_EA_DECEPTION_RGPO_VGPO), "rgpo_vgpo") == 0);
        CHECK(strcmp(fsim_ea_deception_mode_name(FSIM_EA_DECEPTION_FALSE_TARGETS), "false_targets") == 0);
        CHECK(strcmp(fsim_ea_deception_mode_name(-1), "") == 0);
        CHECK(strcmp(fsim_ea_deception_mode_name(5), "") == 0);
        CHECK(strcmp(fsim_ea_deception_mode_name(99), "") == 0);

        fsim_ea_deception_command_init(&dc);
        CHECK(dc.struct_size == sizeof(fsim_ea_deception_command) && dc.version == 1u && dc.reserved == 0);
        CHECK(dc.mode == FSIM_EA_DECEPTION_FALSE_TARGETS && dc.false_target_count == 3);
        CHECK(isnan(dc.azimuth_half_width_rad) && isnan(dc.elevation_half_width_rad));
        CHECK(isnan(dc.frequency_hz) && isnan(dc.bandwidth_hz) && isnan(dc.duration_s) && isnan(dc.false_target_rcs_m2));

        fsim_world_options_init(&wo);
        wo.name = "c-abi-drfm";
        wo.publish = 0;
        wo.workers = 1;
        wo.pin_workers = 0;
        wo.terrain = 0;
        wo.seed = 77;
        wo.jsbsim_root = argc > 1 ? argv[1] : NULL;
        CHECK(fsim_world_create(&wo, &world) == FSIM_OK);

        fsim_vehicle_spec_init(&spec);
        spec.name = "viper-1";
        spec.type = "jsbsim:f16c";
        spec.latitude_deg = 37.64;
        spec.longitude_deg = -122.40;
        spec.altitude_msl_m = 6000.0;
        spec.heading_deg = 90.0;
        spec.airspeed_ms = 220.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &viper) == FSIM_OK);

        fsim_vehicle_spec_init(&spec);
        spec.name = "growler-red";
        spec.type = "jsbsim:ea18g";
        spec.latitude_deg = 37.64;
        spec.longitude_deg = -122.12; /* ~25 km east of viper */
        spec.altitude_msl_m = 6000.0;
        spec.heading_deg = 270.0;
        spec.airspeed_ms = 220.0;
        CHECK(fsim_world_create_vehicle(world, &spec, &growler) == FSIM_OK);

        pcount = fsim_vehicle_payload_count(world, growler);
        jammer_idx = pcount;
        for (pi = 0; pi < pcount; ++pi) {
            fsim_payload_info_init(&pinfo);
            if (fsim_vehicle_payload(world, growler, pi, &pinfo) == FSIM_OK &&
                strcmp(fsim_payload_family_name(pinfo.family), "electronic_attack") == 0) {
                jammer_idx = pi;
                break;
            }
        }
        CHECK(jammer_idx < pcount);

        pcount = fsim_vehicle_payload_count(world, viper);
        radar_idx = pcount;
        for (pi = 0; pi < pcount; ++pi) {
            fsim_payload_info_init(&pinfo);
            if (fsim_vehicle_payload(world, viper, pi, &pinfo) == FSIM_OK &&
                strcmp(fsim_payload_family_name(pinfo.family), "air_radar") == 0) {
                radar_idx = pi;
                break;
            }
        }
        CHECK(radar_idx < pcount);

        CHECK(fsim_agent_create(world, growler, "growler-agent", &growler_agent) == FSIM_OK);
        CHECK(fsim_agent_create(world, viper, "viper-agent", &viper_agent) == FSIM_OK);

        /* All C adapter argument & Agent-scope refusal paths */
        CHECK(fsim_vehicle_ea_deception(NULL, growler, &dc, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        CHECK(fsim_vehicle_ea_deception(world, growler, NULL, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        bad = dc; bad.struct_size = (uint32_t)(sizeof(fsim_ea_deception_command) - 4);
        CHECK(fsim_vehicle_ea_deception(world, growler, &bad, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        bad = dc; bad.version = 2u;
        CHECK(fsim_vehicle_ea_deception(world, growler, &bad, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        bad = dc; bad.reserved = 1;
        CHECK(fsim_vehicle_ea_deception(world, growler, &bad, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        bad = dc; bad.payload = 0x10000u;
        CHECK(fsim_vehicle_ea_deception(world, growler, &bad, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        bad = dc; bad.mode = -1;
        CHECK(fsim_vehicle_ea_deception(world, growler, &bad, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        bad = dc; bad.mode = 5;
        CHECK(fsim_vehicle_ea_deception(world, growler, &bad, NULL, &mr) == FSIM_INVALID_ARGUMENT);
        dc.payload = jammer_idx;
        dc.mode = FSIM_EA_DECEPTION_FALSE_TARGETS;
        CHECK(fsim_vehicle_ea_deception(viper_agent, growler, &dc, NULL, &mr) == FSIM_NOT_ALLOWED);

        /* Power up jammer & victim radar, inject 4 DRFM false targets, verify victim radar & Agent truth==0 */
        CHECK(fsim_vehicle_payload_state(world, growler, jammer_idx, FSIM_PAYLOAD_OPERATE, NULL, &mr) == FSIM_OK);
        CHECK(fsim_vehicle_payload_state(world, viper, radar_idx, FSIM_PAYLOAD_OPERATE, NULL, &mr) == FSIM_OK);
        CHECK(fsim_world_step(world, 200) == FSIM_OK);

        dc.false_target_count = 4;
        dc.frequency_hz = 9.86e9;
        dc.bandwidth_hz = 40.0e6;
        dc.range_offset_m = 1800.0;
        CHECK(fsim_vehicle_ea_deception(growler_agent, growler, &dc, NULL, &mr) == FSIM_OK &&
              mr.status == FSIM_COMMAND_ACCEPTED && mr.activity != 0);

        fsim_amti_command_init(&ac);
        ac.payload = radar_idx;
        ac.mode = FSIM_AMTI_TRACK_WHILE_SCAN;
        ac.range_scale_m = 60000.0;
        ac.azimuth_half_width_rad = 0.5;
        CHECK(fsim_vehicle_amti_search(world, viper, &ac, NULL, &mr) == FSIM_OK && mr.status == FSIM_COMMAND_ACCEPTED);
        CHECK(fsim_world_step(world, 90) == FSIM_OK);

        for (ti = 0; ti < 16; ++ti) fsim_amti_track_init(&trks[ti]);
        CHECK(fsim_vehicle_amti_tracks(viper_agent, viper, radar_idx, trks, 16, &tcount) == FSIM_OK);
        CHECK(tcount >= 2u); /* real growler + DRFM false targets */
        for (ti = 0; ti < tcount && ti < 16u; ++ti) CHECK(trks[ti].truth == 0u);

        fsim_world_destroy(viper_agent);
        fsim_world_destroy(growler_agent);
        fsim_world_destroy(world);
    }
    printf("c abi ok\n");
    return 0;
}
