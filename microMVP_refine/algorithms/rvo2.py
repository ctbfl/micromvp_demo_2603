"""
Path Planning Using RVO2 - Pure Python Implementation
"""
import math

def _norm(v):
    return math.sqrt(v[0]**2 + v[1]**2)

def _normalize(v):
    n = _norm(v)
    if n < 1e-8:
        return (0.0, 0.0)
    return (v[0]/n, v[1]/n)

def _dot(a, b):
    return a[0]*b[0] + a[1]*b[1]

def _sub(a, b):
    return (a[0]-b[0], a[1]-b[1])

def _add(a, b):
    return (a[0]+b[0], a[1]+b[1])

def _scale(v, s):
    return (v[0]*s, v[1]*s)

def _compute_rvo_velocity(pos, pref_vel, other_agents, radius, max_speed, dt=0.1):
    """Compute RVO2 velocity for one agent."""
    vx, vy = pref_vel
    
    for other_pos, other_vel in other_agents:
        rel_pos = _sub(other_pos, pos)
        rel_vel = (vx - other_vel[0], vy - other_vel[1])
        dist = _norm(rel_pos)
        combined_radius = radius * 2.0
        
        if dist < 1e-8:
            continue
            
        # Check if on collision course
        if dist < combined_radius:
            # Already overlapping - push apart
            push = _scale(_normalize(_sub(pos, other_pos)), max_speed)
            vx, vy = push
            continue
        
        # Time to collision
        rel_speed = _norm(rel_vel)
        if rel_speed < 1e-8:
            continue
            
        # Project relative velocity onto collision cone
        dot = _dot(rel_pos, rel_vel)
        if dot >= 0:
            continue  # Moving apart
            
        # Simple avoidance: if too close, steer away
        if dist < combined_radius * 3.0:
            perp = (-rel_pos[1]/dist, rel_pos[0]/dist)
            avoid_strength = (combined_radius * 3.0 - dist) / (combined_radius * 3.0)
            vx += perp[0] * avoid_strength * max_speed * 0.5
            vy += perp[1] * avoid_strength * max_speed * 0.5
    
    # Clamp to max speed
    speed = math.sqrt(vx**2 + vy**2)
    if speed > max_speed:
        vx = vx / speed * max_speed
        vy = vy / speed * max_speed
    
    return (vx, vy)

def GetPath(locs, goals, wb, bound):
    n = len(locs)
    paths = [list() for _ in range(n)]
    radius = wb * 1.75
    max_speed = 1.5
    dt = 0.1
    goal_thresh = radius * 0.8
    max_steps = 500

    # Current positions and velocities
    positions = [(float(locs[i][0]), float(locs[i][1])) for i in range(n)]
    velocities = [(0.0, 0.0)] * n
    goals_f = [(float(goals[i][0]), float(goals[i][1])) for i in range(n)]

    for step in range(max_steps):
        new_velocities = []
        
        for i in range(n):
            pos = positions[i]
            goal = goals_f[i]
            dx = goal[0] - pos[0]
            dy = goal[1] - pos[1]
            dist = math.sqrt(dx**2 + dy**2)
            
            if dist < goal_thresh:
                pref_vel = (0.0, 0.0)
            else:
                speed = min(max_speed, dist / dt)
                pref_vel = (dx/dist * speed, dy/dist * speed)
            
            # Other agents info
            others = [(positions[j], velocities[j]) for j in range(n) if j != i]
            vel = _compute_rvo_velocity(pos, pref_vel, others, radius, max_speed, dt)
            new_velocities.append(vel)
        
        velocities = new_velocities
        
        # Update positions
        for i in range(n):
            px = positions[i][0] + velocities[i][0] * dt
            py = positions[i][1] + velocities[i][1] * dt
            positions[i] = (px, py)
            paths[i].append((px, py))
        
        # Check if all reached goals
        all_done = all(
            math.sqrt((positions[i][0]-goals_f[i][0])**2 + (positions[i][1]-goals_f[i][1])**2) < goal_thresh
            for i in range(n)
        )
        if all_done:
            break

    return paths