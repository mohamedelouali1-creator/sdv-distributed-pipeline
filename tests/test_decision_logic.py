import math, random, sys
sys.path.insert(0, 'common')
sys.path.insert(0, 'hcp')
import decision_maker as dm

def ref_set_steering(state, wheel):
    s = state['steering']
    wheel = max(s - 0.1, min(s + 0.1, wheel))
    state['steering'] = wheel
    return max(-0.5, min(0.5, wheel))

def ref_pid_update(pid, angle):
    # LinePID logic
    if pid['reset_needed']:
        pid['old'] = angle
        pid['integral'] = 0.0
        pid['reset_needed'] = False
    if (math.copysign(1.0, angle) < 0) != (math.copysign(1.0, pid['old']) < 0):
        pid['integral'] = 0.0
    diff = angle - pid['old']
    if -30.0 < pid['integral'] < 30.0:
        pid['integral'] += angle
    pid['old'] = angle
    return 0.25*angle + 0.006*pid['integral'] + 2.0*diff

def ref_decide(steering_state, pid, base_speed, line_angle_or_none, obs):
    st = steering_state['steering']
    line_ok = (line_angle_or_none is not None) and math.isfinite(line_angle_or_none)
    obstacle = (obs is not None) and math.isfinite(obs[0]) and math.isfinite(obs[1])
    enabled, speed = True, float(base_speed)
    if obstacle:
        ang, dist = obs
        dist = max(dist, 0.1)
        obs_st = st
        if 0.0 < ang < 0.4:
            obs_st = st + (ang - 0.25)/dist
        elif ang > -0.4:
            obs_st = st + (ang + 0.25)/dist
        steer = st
        if line_ok:
            ls = ref_pid_update(pid, line_angle_or_none)
            if obs_st > 0 and ls > 0:
                steer = max(obs_st, ls)
            elif obs_st < 0 and ls < 0:
                steer = min(obs_st, ls)
        else:
            pid['reset_needed'] = True
        # set_steering
        w = steer
        w = max(st - 0.1, min(st + 0.1, w))
        steering_state['steering'] = w
        out = max(-0.5, min(0.5, w))
    elif line_ok:
        ls = ref_pid_update(pid, line_angle_or_none)
        w = ls
        w = max(st - 0.1, min(st + 0.1, w))
        steering_state['steering'] = w
        out = max(-0.5, min(0.5, w))
    else:
        pid['reset_needed'] = True
        enabled, speed = False, 0.0
        out = max(-0.5, min(0.5, steering_state['steering']))
    return out, speed, enabled

def run():
    random.seed(42)
    maxerr = 0.0
    for trial in range(10000):
        # random reset state
        h = dm.DecisionMaker.__new__(dm.DecisionMaker)
        # init minimal
        h._base_speed = 50.0
        h._steering_state = random.uniform(-0.5, 0.5)
        h._pid = dm.LinePID()
        # sync pid state
        ref_pid = {'old': 0.0, 'integral': 0.0, 'reset_needed': False}
        # align pid internals with hcp pid
        h._pid.old = ref_pid['old']
        h._pid.integral = ref_pid['integral']
        h._pid.reset_needed = ref_pid['reset_needed']
        ref_state = {'steering': h._steering_state}
        # random sequence of 5 steps
        for _ in range(5):
            # random inputs
            if random.random() < 0.4:
                line = None
            else:
                line = random.choice([float('nan'), -0.0, random.uniform(-0.6, 0.6)])
                if random.random() < 0.1:
                    line = None
            if random.random() < 0.5:
                obs = None
            else:
                ang = random.uniform(-0.6, 0.6)
                dist = random.uniform(0.1, 25.0)
                # sometimes nan
                if random.random() < 0.1:
                    ang = float('nan')
                obs = (ang, dist) if not (isinstance(ang, float) and math.isnan(ang)) else None
            # build ProcessedPerception-like via simple object
            class P: pass
            p = P()
            p.line_detected = line is not None and math.isfinite(line) if line is not None else False
            p.yellow_line_angle = line if (line is not None and math.isfinite(line)) else float('nan')
            p.obstacle_detected = obs is not None
            p.obstacle_angle = (obs[0] if obs else float('nan'))
            p.obstacle_distance = (obs[1] if obs else float('nan'))
            # sync pid state before decide (hcp uses its own pid; ref uses ref_pid)
            # We need hcp pid to match ref_pid state. Copy ref->hcp before
            h._pid.old = ref_pid['old']
            h._pid.integral = ref_pid['integral']
            h._pid.reset_needed = ref_pid['reset_needed']
            h._steering_state = ref_state['steering']
            out_h, sp_h, en_h = h._decide_frame(p)
            # ref uses ref_pid; but hcp modified its pid. For ref, use a copy? 
            # Run ref with ref_pid (same starting state)
            # Re-sync: ref_pid already at pre-state? We overwrote hcp pid from ref_pid before, 
            # and _decide_frame mutated h._pid. Need ref to mutate ref_pid. ref_decide mutates ref_pid passed.
            # But we passed ref_pid? ref_decide takes pid dict and mutates it. Let's call with ref_pid copy at pre-state.
            # We already mutated ref_pid? No, we haven't called ref yet. But hcp mutated h._pid. ref_pid still pre-state.
            # Good. Call ref now.
            out_r, sp_r, en_r = ref_decide(ref_state, ref_pid, 50.0, (line if (line is not None and math.isfinite(line)) else None), obs)
            # Now sync back ref_pid -> hcp? For next step, hcp pid should equal ref pid. 
            # But _decide_frame already updated hcp pid. ref_decide updated ref_pid. They should match if logic matches.
            err = max(abs(out_h - out_r), abs(sp_h - sp_r))
            if en_h != en_r:
                err = 1.0
            if err > maxerr:
                maxerr = err
            if err > 1e-9:
                print("MISMATCH", trial, out_h, out_r, sp_h, sp_r, en_h, en_r, line, obs)
                return 1
    print("OK maxerr", maxerr)
    return 0

if __name__ == "__main__":
    sys.exit(run())
