function [q1, q2, q3, q4] = Trajectory(t)
% #=============================================================================
% 4-DOF QUINTIC TRAJECTORY GENERATOR FOR SIMSCAPE INVERSE DYNAMICS
% #=============================================================================
% Trajectory Timing:
%   Phase 1 (0.0s -> 1.5s): Arm unfolds to full horizontal cantilever extension
%   Phase 2 (1.5s -> 2.0s): Static cantilever hold (isolates gravity torque)
%   Phase 3 (2.0s -> 3.5s): 90° Base yaw slew under full dynamic cantilever load
%   Phase 4 (3.5s -> 4.0s): Slew settles at final placement position
%
% Output Units: Radians (Expected by Simscape Revolute Joint motion ports)
% #=============================================================================

    % Joint Waypoints (Defined in Degrees for easy adjustment)
    % Joint 1: Base Yaw
    j1_home  =   0.0;
    j1_reach =   0.0;
    j1_slew  =  90.0;

    % Joint 2: Shoulder Pitch (Stowed at 60° -> Lowers to 0° horizontal)
    j2_home  =  60.0;
    j2_reach =   0.0;

    % Joint 3: Elbow Pitch (Folded at -60° -> Opens to 0° inline)
    j3_home  = -60.0;
    j3_reach =   0.0;

    % Joint 4: Wrist Pitch (0° -> -90° pointing downward to ground)
    j4_home  =   0.0;
    j4_reach = -90.0;

    % -------------------------------------------------------------------------
    % Phase 1: Cantilever Unfolding Profile (t = 0.0s to 1.5s)
    % -------------------------------------------------------------------------
    s_extend = quintic_step(t, 0.0, 1.5);

    q2_deg = j2_home + (j2_reach - j2_home) * s_extend;
    q3_deg = j3_home + (j3_reach - j3_home) * s_extend;
    q4_deg = j4_home + (j4_reach - j4_home) * s_extend;

    % -------------------------------------------------------------------------
    % Phase 2 & 3: Base Yaw Slew Profile (t = 2.0s to 3.5s)
    % -------------------------------------------------------------------------
    s_slew = quintic_step(t, 2.0, 3.5);

    q1_deg = j1_home + (j1_slew - j1_home) * s_slew;

    % -------------------------------------------------------------------------
    % Convert to Radians for Simscape Ports
    % -------------------------------------------------------------------------
    q1 = deg2rad(q1_deg);
    q2 = deg2rad(q2_deg);
    q3 = deg2rad(q3_deg);
    q4 = deg2rad(q4_deg);
end

% =============================================================================
% HELPER FUNCTION: C2-Continuous Quintic Polynomial Step (Equivalent to STEP5)
% s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5  where tau in [0, 1]
% =============================================================================
function s = quintic_step(time, t_start, t_end)
    if time <= t_start
        s = 0.0;
    elseif time >= t_end
        s = 1.0;
    else
        tau = (time - t_start) / (t_end - t_start);
        s = 10.0 * (tau^3) - 15.0 * (tau^4) + 6.0 * (tau^5);
    end
end