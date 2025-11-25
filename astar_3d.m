function [path, stats] = astar_3d(scenario)
% A* 3D Path Planner with visualization & metrics
% Same plotting style and metrics as the Potential Fields planner.

tic; % start timer

%% Grid Resolution (you can adjust)
res = 10;   % meters per cell

%% Build grid
[xGrid, yGrid, zGrid] = build_grid(scenario, res);

%% Visualization
%figure; 
hold on; grid on;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('A* 3D Path Planning (with Buildings)');
view(45,30);

draw_buildings_for_astar(scenario);

plot3(scenario.start(1),scenario.start(2),scenario.start(3), ...
    'go','MarkerSize',10,'LineWidth',2);
plot3(scenario.goal(1),scenario.goal(2),scenario.goal(3), ...
    'mo','MarkerSize',10,'LineWidth',2);

%% Convert coordinates to grid indices
startNode = world_to_grid(scenario.start, res);
goalNode  = world_to_grid(scenario.goal, res);

%% OPEN & CLOSED sets
open = containers.Map();
closed = containers.Map();

key = node_key(startNode);
open(key) = struct('pos',startNode,'g',0,'f',heuristic(startNode,goalNode));

%% Parent map
parent = containers.Map();

stats.nodes_expanded = 0;

%% A* MAIN LOOP
while ~isempty(open)

    % Select node with lowest f
    [currentKey, current] = pop_best_node(open);
    closed(currentKey) = current;

    stats.nodes_expanded = stats.nodes_expanded + 1;

    % Check goal
    if norm(current.pos - goalNode) < 1
        % reconstruct
        path = reconstruct_path(parent, current.pos, res);
        stats.computation_time = toc;
        stats.path_length = calculate_path_length(path);

        %% Final path plot
        plot3(path(:,1), path(:,2), path(:,3), 'k-', 'LineWidth', 2);

        %% Print metrics
        fprintf("\n=== A* RESULTS ===\n");
        fprintf("Nodes expanded:     %d\n", stats.nodes_expanded);
        fprintf("Computation time:   %.3f s\n", stats.computation_time);
        fprintf("Path length:        %.2f m\n", stats.path_length);
        fprintf("=====================\n");

        return;
    end

    %% Expand neighbors
    nbrs = get_neighbors(current.pos, xGrid, yGrid, zGrid);

    for i = 1:size(nbrs,1)
        npos = nbrs(i,:);

        nkey = node_key(npos);
        if isKey(closed, nkey)
            continue;
        end

        % Validate movement
        if ~is_valid_transition(current.pos, npos, scenario, res)
            continue;
        end

        g_new = current.g + norm(npos - current.pos);

        if ~isKey(open, nkey) || g_new < open(nkey).g
            parent(nkey) = current.pos;
            open(nkey) = struct( ...
                'pos', npos, ...
                'g', g_new, ...
                'f', g_new + heuristic(npos, goalNode));
        end
    end
end

error("A*: No valid path found.");

end
function [xGrid, yGrid, zGrid] = build_grid(scenario, res)
    xGrid = scenario.area.x_lim(1):res:scenario.area.x_lim(2);
    yGrid = scenario.area.y_lim(1):res:scenario.area.y_lim(2);
    zGrid = scenario.min_altitude:res:scenario.max_altitude;
end
function k = node_key(n)
    k = sprintf('%d_%d_%d', n(1), n(2), n(3));
end
function h = heuristic(n, goal)
    h = norm(n - goal);
end
function [bestKey, bestNode] = pop_best_node(open)
    keys = open.keys;
    bestKey = keys{1};
    bestNode = open(bestKey);
    for i = 2:length(keys)
        k = keys{i};
        if open(k).f < bestNode.f
            bestKey = k;
            bestNode = open(k);
        end
    end
    remove(open,bestKey);
end
function nbrs = get_neighbors(pos, xg, yg, zg)

dirs = [];
for dx = -1:1
    for dy = -1:1
        for dz = -1:1
            if ~(dx==0 && dy==0 && dz==0)
                dirs = [dirs; dx dy dz];
            end
        end
    end
end

nbrs = pos + dirs;
end
function ok = is_valid_transition(a, b, scenario, res)
    % Convert grid -> world
    p1 = b * res;
    
    % Check boundaries
    if p1(1) < scenario.area.x_lim(1) || p1(1) > scenario.area.x_lim(2)
        ok = false; return;
    end
    if p1(2) < scenario.area.y_lim(1) || p1(2) > scenario.area.y_lim(2)
        ok = false; return;
    end
    if p1(3) < scenario.min_altitude || p1(3) > scenario.max_altitude
        ok = false; return;
    end

    % Check safety margin against each building
    for i = 1:size(scenario.buildings,1)
        bld = scenario.buildings(i,:);
        bx=bld(1); by=bld(2); bz=bld(3);
        w=bld(4); d=bld(5); h=bld(6);
        
        if p1(1)>=bx-scenario.safety_margin && ...
           p1(1)<=bx+w+scenario.safety_margin && ...
           p1(2)>=by-scenario.safety_margin && ...
           p1(2)<=by+d+scenario.safety_margin && ...
           p1(3)>=bz-scenario.safety_margin && ...
           p1(3)<=bz+h+scenario.safety_margin
           ok = false; return;
        end
    end
    
    ok = true;
end
function path = reconstruct_path(parent, current, res)

    path = [];
    key = node_key(current);

    while isKey(parent, key)
        worldPos = current * res;
        path = [worldPos; path];
        current = parent(key);
        key = node_key(current);
    end

    % Add starting point
    path = [current * res; path];
end
function n = world_to_grid(p, res)
    n = round(p ./ res);
end
function draw_buildings_for_astar(scenario)
B = scenario.buildings;

for i = 1:size(B,1)
    x=B(i,1); y=B(i,2); z=B(i,3);
    w=B(i,4); d=B(i,5); h=B(i,6);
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
function L = calculate_path_length(path)
    if size(path,1) < 2
        L = 0;
        return;
    end
    diffs = diff(path,1,1);
    L = sum( sqrt(sum(diffs.^2,2)) );
end
