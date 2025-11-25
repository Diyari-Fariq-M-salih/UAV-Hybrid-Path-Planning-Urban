function [path, stats] = reactive_potential_fields(scenario)
% REACTIVE_POTENTIAL_FIELDS with visualization + metrics.
% Local planner using attractive/repulsive forces + building visualization.

%% Start timing
tic;

%% Parameters
k_att = 4;
k_rep = 800;
d0    = scenario.safety_margin;
step_size = 1.5;
max_iters = 3000;
goal_tolerance = 3;

pos = scenario.start;
path = pos;

stats.iterations = 0;
stats.local_minima = false;

%% ---- Visualization of Environment ----
%figure; 
hold on; grid on;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('Potential Fields Path Planning (with Buildings)');
view(45,30);

% Draw buildings
draw_buildings_for_pf(scenario);

% Plot start & goal
plot3(scenario.start(1),scenario.start(2),scenario.start(3), ...
    'go','MarkerSize',10,'LineWidth',2);
plot3(scenario.goal(1),scenario.goal(2),scenario.goal(3), ...
    'mo','MarkerSize',10,'LineWidth',2);

%% MAIN LOOP
for iter = 1:max_iters

    stats.iterations = iter;

    % Forces
    F_att = attractive_force(pos, scenario.goal, k_att);
    F_rep = repulsive_force(pos, scenario, k_rep, d0);
    F = F_att + F_rep;

    % Local minimum check
    if norm(F) < 1e-3
        stats.local_minima = true;
        warning("Potential Fields: Stuck in a local minimum.");
        break;
    end

    % Update position
    pos_new = pos + step_size * F / (norm(F) + 1e-9);
    pos_new(3) = min(max(pos_new(3), scenario.min_altitude), scenario.max_altitude);

    % Keep inside map
    pos_new(1) = min(max(pos_new(1), scenario.area.x_lim(1)), scenario.area.x_lim(2));
    pos_new(2) = min(max(pos_new(2), scenario.area.y_lim(1)), scenario.area.y_lim(2));

    % Append to path
    path = [path; pos_new];
    pos = pos_new;

    % Live path plot
    plot3(pos(1),pos(2),pos(3),'.k','MarkerSize',8);

    % Goal reached
    if norm(pos - scenario.goal) < goal_tolerance
        disp("Potential Fields: Goal reached.");
        break;
    end
end

%% Final Path Plot
plot3(path(:,1), path(:,2), path(:,3), 'k-', 'LineWidth', 2);

%% ---- METRICS ----
stats.computation_time = toc;
stats.path_length = calculate_path_length(path);

fprintf("\n=== POTENTIAL FIELDS RESULTS ===\n");
fprintf("Iterations:          %d\n", stats.iterations);
fprintf("Computation Time:    %.3f s\n", stats.computation_time);
fprintf("Path Length:         %.2f m\n", stats.path_length);
fprintf("Local Minima:        %d\n", stats.local_minima);
fprintf("================================\n");

end
function F = attractive_force(q, goal, k_att)
    F = -k_att * (q - goal);
end
function F_rep = repulsive_force(pos, scenario, k_rep, d0)

F_rep = [0 0 0];   % initialize

buildings = scenario.buildings;

for i = 1:size(buildings,1)
    bx = buildings(i,1);
    by = buildings(i,2);
    bz = buildings(i,3);
    w  = buildings(i,4);
    d  = buildings(i,5);
    h  = buildings(i,6);

    % Building bounding box
    xmin = bx;
    xmax = bx + w;
    ymin = by;
    ymax = by + d;
    zmin = bz;
    zmax = bz + h;

    % Compute distance from pos to the box
    dx = max([xmin - pos(1), 0, pos(1) - xmax]);
    dy = max([ymin - pos(2), 0, pos(2) - ymax]);
    dz = max([zmin - pos(3), 0, pos(3) - zmax]);

    dist = norm([dx dy dz]);

    % If inside the safety influence region
    if dist < d0 && dist > 0
        % Gradient direction away from obstacle
        direction = [(pos(1) - max(min(pos(1), xmax), xmin)), ...
                     (pos(2) - max(min(pos(2), ymax), ymin)), ...
                     (pos(3) - max(min(pos(3), zmax), zmin))];
        direction = direction / (norm(direction) + 1e-9);

        % Repulsive force
        F_rep = F_rep + k_rep * ((1/dist) - (1/d0)) * (1/(dist^2)) * direction;
        F_rep = 1*F_rep;
    end
end

end
function L = calculate_path_length(path)
    diffs = diff(path);
    L = sum( sqrt(sum(diffs.^2,2)) );
end
function draw_buildings_for_pf(scenario)

B = scenario.buildings;

for i = 1:size(B,1)
    x = B(i,1);
    y = B(i,2);
    z = B(i,3);
    w = B(i,4);
    d = B(i,5);
    h = B(i,6);

    draw_single_box(x, y, z, w, d, h);
end

end
function draw_single_box(x, y, z, w, d, h)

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

