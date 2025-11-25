function [path, stats] = rrt_3d(scenario)
% RRT_3D  Simple 3D RRT planner with plotting.
%
%   [path, stats] = rrt_3d(scenario)
%
%   scenario : struct from create_urban_mission()
%   path     : Nx3 waypoints (in world coordinates)
%   stats    : struct (iterations, computation_time, path_length)

tic;

% ----------------- RRT PARAMETERS -----------------
max_iters  = 6000;      % maximum number of samples
step_size  = 20;        % distance to extend tree at each step (meters)
goal_radius = 10;       % if within this distance -> we consider goal reached

% World bounds
x_min = scenario.area.x_lim(1);
x_max = scenario.area.x_lim(2);
y_min = scenario.area.y_lim(1);
y_max = scenario.area.y_lim(2);
z_min = scenario.min_altitude;
z_max = scenario.max_altitude;

% ----------------- INITIALIZE TREE -----------------
nodes = [];            % tree nodes (Nx3)
parents = [];          % parent index for each node

start = scenario.start;
goal  = scenario.goal;

nodes(1,:) = start;
parents(1) = 0;        % root has no parent

% ----------------- PLOTTING SETUP -----------------
figure; hold on; grid on;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('RRT 3D Path Planning');
view(45,30);

draw_buildings_rrt(scenario);

plot3(start(1), start(2), start(3), 'go', 'MarkerSize', 10, 'LineWidth', 2);
plot3(goal(1),  goal(2),  goal(3),  'mo', 'MarkerSize', 10, 'LineWidth', 2);

xlim(scenario.area.x_lim);
ylim(scenario.area.y_lim);
zlim(scenario.area.z_lim);

% ----------------- MAIN RRT LOOP -----------------
goal_reached = false;
goal_idx     = -1;

for iter = 1:max_iters

    % 1) Sample a random point in free space
    rand_point = [ ...
        x_min + (x_max - x_min)*rand, ...
        y_min + (y_max - y_min)*rand, ...
        z_min + (z_max - z_min)*rand ];

    % 2) Find nearest node in the tree
    dists = vecnorm(nodes - rand_point, 2, 2);
    [~, nearest_idx] = min(dists);
    nearest_node = nodes(nearest_idx, :);

    % 3) Steer from nearest node toward the random point
    dir = rand_point - nearest_node;
    dist_dir = norm(dir);
    if dist_dir == 0
        continue;
    end
    dir = dir / dist_dir;
    new_node = nearest_node + step_size * dir;

    % 4) Check that the edge is valid (inside area, away from buildings)
    if ~is_valid_edge(nearest_node, new_node, scenario)
        continue;
    end

    % 5) Add new node to the tree
    nodes(end+1,:) = new_node;
    parents(end+1) = nearest_idx;

    % Draw tree edge (light line)
    plot3([nearest_node(1) new_node(1)], ...
          [nearest_node(2) new_node(2)], ...
          [nearest_node(3) new_node(3)], ...
          'c-');

    drawnow limitrate;

    % 6) Check if we are close enough to goal
    if norm(new_node - goal) < goal_radius
        goal_reached = true;
        goal_idx = size(nodes,1);
        break;
    end
end

% ----------------- BUILD FINAL PATH -----------------
if ~goal_reached
    warning('RRT: Goal not reached within max_iters. Returning empty path.');
    path = [];
    stats.iterations       = iter;
    stats.computation_time = toc;
    stats.path_length      = 0;
    return;
end

% Reconstruct path from goal_idx back to start
path = [];
current_idx = goal_idx;
while current_idx ~= 0
    path = [nodes(current_idx,:); path]; %#ok<AGROW>
    current_idx = parents(current_idx);
end

% Plot final path
plot3(path(:,1), path(:,2), path(:,3), 'r-', 'LineWidth', 2);

stats.iterations       = iter;
stats.computation_time = toc;
stats.path_length      = calculate_path_length_rrt(path);

fprintf('\n=== RRT RESULTS ===\n');
fprintf('Iterations:        %d\n', stats.iterations);
fprintf('Computation time:  %.3f s\n', stats.computation_time);
fprintf('Path length:       %.2f m\n', stats.path_length);
fprintf('====================\n');

end

% =========================================================
%   HELPER: Check edge validity (simple collision check)
% =========================================================
function ok = is_valid_edge(p1, p2, scenario)
    % Sample several points along the segment p1->p2
    num_samples = 10;
    for i = 1:num_samples
        t = i / num_samples;
        p = (1-t)*p1 + t*p2;

        % Check bounds
        if p(1) < scenario.area.x_lim(1) || p(1) > scenario.area.x_lim(2) || ...
           p(2) < scenario.area.y_lim(1) || p(2) > scenario.area.y_lim(2) || ...
           p(3) < scenario.min_altitude  || p(3) > scenario.max_altitude
            ok = false; return;
        end

        % Check safety margin around buildings
        for k = 1:size(scenario.buildings,1)
            b = scenario.buildings(k,:);
            bx=b(1); by=b(2); bz=b(3);
            w=b(4); d=b(5); h=b(6);

            if p(1) >= bx - scenario.safety_margin && ...
               p(1) <= bx + w + scenario.safety_margin && ...
               p(2) >= by - scenario.safety_margin && ...
               p(2) <= by + d + scenario.safety_margin && ...
               p(3) >= bz - scenario.safety_margin && ...
               p(3) <= bz + h + scenario.safety_margin
                ok = false; return;
            end
        end
    end

    ok = true;
end

% =========================================================
%   HELPER: Draw all buildings
% =========================================================
function draw_buildings_rrt(scenario)
B = scenario.buildings;
for i = 1:size(B,1)
    x=B(i,1); y=B(i,2); z=B(i,3);
    w=B(i,4); d=B(i,5); h=B(i,6);
    draw_single_box_rrt(x,y,z,w,d,h);
end
end

function draw_single_box_rrt(x, y, z, w, d, h)
vx = [x x+w x+w x x x+w x+w x];
vy = [y y y+d y+d y y y+d y+d];
vz = [z z z z z+h z+h z+h z+h];

faces = [
    1 2 3 4;
    5 6 7 8;
    1 2 6 5;
    2 3 7 6;
    3 4 8 7;
    4 1 5 8
];

patch('Vertices',[vx' vy' vz'], ...
      'Faces',faces, ...
      'FaceColor',[0.8 0.8 0.8], ...
      'FaceAlpha',0.3, ...
      'EdgeColor','k');
end

% =========================================================
%   HELPER: Path length
% =========================================================
function L = calculate_path_length_rrt(path)
    if size(path,1) < 2
        L = 0;
        return;
    end
    diffs = diff(path,1,1);
    L = sum( sqrt(sum(diffs.^2,2)) );
end
