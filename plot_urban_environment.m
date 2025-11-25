function plot_urban_environment(scenario)
% PLOT_URBAN_ENVIRONMENT  Visualize the 3D urban environment.

    figure; 
    hold on;
    grid on;
    box on;
    view(3);      % 3D view
    axis equal;

    % Set axis limits based on scenario area
    xlim(scenario.area.x_lim);
    ylim(scenario.area.y_lim);
    zlim(scenario.area.z_lim);

    xlabel('X [m]');
    ylabel('Y [m]');
    zlabel('Z [m]');
    title(scenario.name);

    % --- Plot buildings as 3D boxes ---
    buildings = scenario.buildings;  % [x y z width depth height risk]

    for i = 1:size(buildings, 1)
        x      = buildings(i,1);
        y      = buildings(i,2);
        z      = buildings(i,3);
        width  = buildings(i,4);
        depth  = buildings(i,5);
        height = buildings(i,6);
        risk   = buildings(i,7);

        % Choose color based on risk level
        switch risk
            case 1
                col = [0.3 0.8 0.3];   % green-ish (low risk)
            case 2
                col = [0.9 0.7 0.2];   % orange (medium risk)
            case 3
                col = [0.9 0.2 0.2];   % red (high risk)
            otherwise
                col = [0.5 0.5 0.5];   % gray (fallback)
        end

        % Draw a cuboid (box)
        draw_building_box(x, y, z, width, depth, height, col);
    end

    % --- Plot start and goal points ---
    plot3(scenario.start(1), scenario.start(2), scenario.start(3), ...
        'bo', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
    text(scenario.start(1), scenario.start(2), scenario.start(3)+3, ...
        'Start', 'Color', 'b', 'FontWeight', 'bold');

    plot3(scenario.goal(1), scenario.goal(2), scenario.goal(3), ...
        'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
    text(scenario.goal(1), scenario.goal(2), scenario.goal(3)+3, ...
        'Goal', 'Color', 'g', 'FontWeight', 'bold');

    legend({'Buildings','Start','Goal'}, 'Location', 'bestoutside');

    hold off;
end


function draw_building_box(x, y, z, width, depth, height, col)
% Helper: draw a single rectangular building as a 3D patch box.

    % 8 corners of the box
    X = [x,           x+width,  x+width,  x,        x,        x+width,  x+width,  x       ];
    Y = [y,           y,        y+depth,  y+depth,  y,        y,        y+depth,  y+depth ];
    Z = [z,           z,        z,        z,        z+height, z+height, z+height, z+height];

    % Define faces as groups of 4 vertices
    faces = [ ...
        1 2 3 4;  % bottom
        5 6 7 8;  % top
        1 2 6 5;  % side
        2 3 7 6;  % side
        3 4 8 7;  % side
        4 1 5 8]; % side

    patch('Vertices', [X' Y' Z'], ...
          'Faces', faces, ...
          'FaceColor', col, ...
          'FaceAlpha', 0.5, ...   % transparent so you can see inside
          'EdgeColor', 'k');
end
