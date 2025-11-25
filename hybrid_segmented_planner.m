function [path_hybrid, stats] = hybrid_segmented_planner(scenario)
% HYBRID_SEGMENTED_PLANNER
% 1) Run global A*, RRT, PF once to get full paths.
% 2) Use the A* path as a "backbone" and divide it into segments.
% 3) For each segment [Pi -> Pj], compute:
%       - A* candidate: the A* sub-path between Pi and Pj
%       - local RRT candidate between Pi and Pj
%       - local PF candidate between Pi and Pj
%    Choose the shortest valid candidate for this segment.
% 4) Concatenate all chosen segments -> green hybrid path.
% 5) Plot A* (black dotted), RRT (blue), PF (purple), Hybrid (green).

%% ----- 1) Run global planners once (for reference paths) -----
[path_astar, stats_astar] = astar_3d(scenario);
[path_rrt,   stats_rrt]   = rrt_3d(scenario);
[path_pf,    stats_pf]    = reactive_potential_fields(scenario);

if isempty(path_astar)
    error('Hybrid: A* did not find any path, cannot build segments.');
end

%% ----- 2) Segment the A* path -----
segment_stride = 5;  % number of points per segment along the A* path
N = size(path_astar,1);

path_hybrid = path_astar(1,:);  % start point
used_methods = {};              % store which method was used per segment

for i = 1:segment_stride:(N-1)
    i_start = i;
    i_end   = min(i + segment_stride, N);

    start_seg = path_astar(i_start,:);
    goal_seg  = path_astar(i_end,:);

    % ---- Candidate 1: A* segment (just take that part of the A* path) ----
    candA_path = path_astar(i_start:i_end,:);
    lenA = segment_length(candA_path);
    okA  = true;

    % ---- Candidate 2: local RRT between start_seg and goal_seg ----
    [candR_path, okR] = local_rrt_segment(start_seg, goal_seg, scenario);
    if okR
        lenR = segment_length(candR_path);
    else
        lenR = inf;
    end

    % ---- Candidate 3: local Potential Fields between start_seg & goal_seg ----
    [candP_path, okP] = local_pf_segment(start_seg, goal_seg, scenario);
    if okP
        lenP = segment_length(candP_path);
    else
        lenP = inf;
    end

    % ---- Choose best candidate for this segment ----
    lengths = [lenA, lenR, lenP];
    ok = [okA, okR, okP];
    lengths(~ok) = inf;

    [~, bestIdx] = min(lengths);

    switch bestIdx
        case 1
            best_seg = candA_path;
            used_methods{end+1} = 'A*'; %#ok<AGROW>
        case 2
            best_seg = candR_path;
            used_methods{end+1} = 'RRT'; %#ok<AGROW>
        case 3
            best_seg = candP_path;
            used_methods{end+1} = 'PF'; %#ok<AGROW>
    end

    % Concatenate, skip first point to avoid duplication
    path_hybrid = [path_hybrid; best_seg(2:end,:)]; %#ok<AGROW>
end

%% ----- 3) Collect stats -----
stats.astar_length   = stats_astar.path_length;
stats.rrt_length     = stats_rrt.path_length;
stats.pf_length      = stats_pf.path_length;
stats.hybrid_length  = segment_length(path_hybrid);
stats.used_methods   = used_methods;

%% ----- 4) Plot all paths in one figure -----
figure; hold on; grid on;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('Segment-wise Hybrid Planner: A*, RRT, PF, Hybrid');
view(45,30);

% Buildings
draw_buildings_hybrid(scenario);

% Start & goal
plot3(scenario.start(1), scenario.start(2), scenario.start(3), ...
      'ko','MarkerSize',8,'LineWidth',2,'MarkerFaceColor','g'); % green filled
plot3(scenario.goal(1),  scenario.goal(2),  scenario.goal(3),  ...
      'ko','MarkerSize',8,'LineWidth',2,'MarkerFaceColor','m'); % magenta filled

% Global A* path (black dotted)
if ~isempty(path_astar)
    plot3(path_astar(:,1), path_astar(:,2), path_astar(:,3), ...
          'k--', 'LineWidth', 1.5);
end

% Global RRT path (blue)
if ~isempty(path_rrt)
    plot3(path_rrt(:,1), path_rrt(:,2), path_rrt(:,3), ...
          'b-', 'LineWidth', 1);
end

% Global PF path (purple)
if ~isempty(path_pf)
    plot3(path_pf(:,1), path_pf(:,2), path_pf(:,3), ...
          'm-', 'LineWidth', 1);
end

% Hybrid path (green)
plot3(path_hybrid(:,1), path_hybrid(:,2), path_hybrid(:,3), ...
      'g-', 'LineWidth', 2.5);

xlim(scenario.area.x_lim);
ylim(scenario.area.y_lim);
zlim(scenario.area.z_lim);

legend('Buildings','Start','Goal', ...
       'A* path','RRT path','PF path','Hybrid (segment-wise best)', ...
       'Location','best');

%% ----- 5) Print summary -----
fprintf('\n=== SEGMENT-WISE HYBRID COMPARISON ===\n');
fprintf('A* total path length:         %.2f m\n', stats.astar_length);
fprintf('RRT total path length:        %.2f m\n', stats.rrt_length);
fprintf('PF total path length:         %.2f m\n', stats.pf_length);
fprintf('HYBRID (segment-wise) length: %.2f m\n', stats.hybrid_length);
fprintf('Methods used per segment:     %s\n', strjoin(stats.used_methods, ', '));
fprintf('=====================================\n');

end

%% ---------- helpers: local RRT and PF for one segment ----------

function [path, ok] = local_rrt_segment(start, goal, scenario)

max_iters   = 300;   % fewer iters, local problem
step_size   = 8;
goal_radius = 5;

nodes   = start;
parents = 0;

x_min = scenario.area.x_lim(1);
x_max = scenario.area.x_lim(2);
y_min = scenario.area.y_lim(1);
y_max = scenario.area.y_lim(2);
z_min = scenario.min_altitude;
z_max = scenario.max_altitude;

goal_reached = false;
goal_idx     = -1;

for iter = 1:max_iters
    rand_point = [ ...
        x_min + (x_max - x_min)*rand, ...
        y_min + (y_max - y_min)*rand, ...
        z_min + (z_max - z_min)*rand ];

    dists = vecnorm(nodes - rand_point, 2, 2);
    [~, nearest_idx] = min(dists);
    nearest_node = nodes(nearest_idx, :);

    dir = rand_point - nearest_node;
    dist_dir = norm(dir);
    if dist_dir == 0, continue; end
    dir = dir / dist_dir;
    new_node = nearest_node + step_size * dir;

    if ~is_valid_point(new_node, scenario)
        continue;
    end

    nodes(end+1,:) = new_node; %#ok<AGROW>
    parents(end+1) = nearest_idx; %#ok<AGROW>

    if norm(new_node - goal) < goal_radius
        goal_reached = true;
        goal_idx = size(nodes,1);
        break;
    end
end

if ~goal_reached
    path = [];
    ok = false;
    return;
end

path = [];
idx = goal_idx;
while idx ~= 0
    path = [nodes(idx,:); path]; %#ok<AGROW>
    idx = parents(idx);
end
ok = true;
end

function [path, ok] = local_pf_segment(start, goal, scenario)

k_att = 1.2;
k_rep = 3500;
d0    = scenario.safety_margin;
step_size = 1.5;
max_iters = 800;
goal_tolerance = 3;

pos = start;
path = pos;

for iter = 1:max_iters
    F_att = -k_att * (pos - goal);
    F_rep = pf_repulsive_force(pos, scenario, k_rep, d0);
    F = F_att + F_rep;

    if norm(F) < 1e-3
        % local minimum
        ok = false;
        return;
    end

    pos_new = pos + step_size * F / (norm(F) + 1e-9);
    pos_new(3) = min(max(pos_new(3), scenario.min_altitude), scenario.max_altitude);
    pos_new(1) = min(max(pos_new(1), scenario.area.x_lim(1)), scenario.area.x_lim(2));
    pos_new(2) = min(max(pos_new(2), scenario.area.y_lim(1)), scenario.area.y_lim(2));

    path = [path; pos_new]; %#ok<AGROW>
    pos = pos_new;

    if norm(pos - goal) < goal_tolerance
        ok = true;
        return;
    end
end

ok = false;  % did not reach goal in time
end

%% ---------- geometry helpers ----------

function ok = is_valid_point(p, scenario)
    if p(1) < scenario.area.x_lim(1) || p(1) > scenario.area.x_lim(2) || ...
       p(2) < scenario.area.y_lim(1) || p(2) > scenario.area.y_lim(2) || ...
       p(3) < scenario.min_altitude  || p(3) > scenario.max_altitude
        ok = false; return;
    end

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
    ok = true;
end

function F_rep = pf_repulsive_force(pos, scenario, k_rep, d0)
F_rep = [0 0 0];
B = scenario.buildings;
for i = 1:size(B,1)
    bx = B(i,1); by = B(i,2); bz = B(i,3);
    w  = B(i,4); d  = B(i,5); h  = B(i,6);

    xmin = bx; xmax = bx + w;
    ymin = by; ymax = by + d;
    zmin = bz; zmax = bz + h;

    dx = max([xmin - pos(1), 0, pos(1) - xmax]);
    dy = max([ymin - pos(2), 0, pos(2) - ymax]);
    dz = max([zmin - pos(3), 0, pos(3) - zmax]);
    dist = norm([dx dy dz]);

    if dist < d0 && dist > 0
        dir = [(pos(1) - max(min(pos(1), xmax), xmin)), ...
               (pos(2) - max(min(pos(2), ymax), ymin)), ...
               (pos(3) - max(min(pos(3), zmax), zmin))];
        dir = dir / (norm(dir) + 1e-9);
        F_rep = F_rep + k_rep * ((1/dist) - (1/d0)) * (1/(dist^2)) * dir;
    end
end
end

function L = segment_length(path)
    if size(path,1) < 2
        L = 0; return;
    end
    diffs = diff(path,1,1);
    L = sum( sqrt(sum(diffs.^2,2)) );
end

%% ---------- building drawing (same style as before) ----------

function draw_buildings_hybrid(scenario)
B = scenario.buildings;
for i = 1:size(B,1)
    x = B(i,1); y = B(i,2); z = B(i,3);
    w = B(i,4); d = B(i,5); h = B(i,6);
    draw_single_box(x,y,z,w,d,h);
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
