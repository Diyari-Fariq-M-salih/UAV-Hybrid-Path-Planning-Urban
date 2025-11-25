function scenario = create_urban_mission()
% Mission-critical urban environment

    % Mission name
    scenario.name='Medical Delivery Emergency Mission';

    % Environment boundaries
    scenario.area=struct( ...
        'x_lim', [0 200], ...
        'y_lim', [0 200], ...
        'z_lim', [0 100] ...
    );

    % Buildings [x y z width depth height risk_level]
    scenario.buildings = [
        30   40    0   50   40   60   3;   % Hospital
        80   20    0   30   30   40   2;   % Office building
        120  80    0   40   35   55   2;   % Commercial center
        20   120   0   35   45   30   1;   % Residential
        150  30    0   25   25   70   3;   % Communication tower
        60   150   0   45   40   35   1    % School
    ];

    % Mission parameters
    scenario.start = [10 10 20];       % Distribution center
    scenario.goal  = [175 100 30];       % Hospital delivery point
    scenario.emergency_level = "high"; % Mission criticality
    scenario.time_constraint = 300;    % 5 min

    % Dynamic constraints
    scenario.weather.wind_speed     = 8;   % m/s
    scenario.weather.wind_direction = 45;  % degrees
    scenario.battery_capacity       = 80;  % percentage

    % Operational constraints
    scenario.safety_margin = 15;  % meters
    scenario.max_altitude  = 80;  % meters
    scenario.min_altitude  = 20;  % meters
    scenario.max_velocity  = 18;  % m/s

end