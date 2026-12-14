function visualizePushScene(c,P,cubeDisplacement)
% VISUALIZEPUSHSCENE
%
% Visualization only.
% Does not send robot movement commands.
% Does not modify professor-provided code.
%
% cubeDisplacement is expressed in meters.

    %% Defaults

    if nargin < 1 || isempty(c)
        c = pushConfig();
    end

    if nargin < 2 || isempty(P)
        p1 = [0.190;0.250;0.070];
    else
        p1 = P.points(:,1);
    end

    if nargin < 3
        cubeDisplacement = 0;
    end

    %% Persistent ROS visualization publisher

    persistent node pub

    if isempty(node)

        node = ros2node('/finalpush_scene');

        pub = ros2publisher( ...
            node, ...
            '/finalpush/scene', ...
            'visualization_msgs/MarkerArray');

        pause(1);

    end

    %% Scene parameters

    u = c.pushDirection(:);

    boardThickness = 0.04;

    boardCenter = [
        (c.boardMin+c.boardMax)/2;
        c.boardZ-boardThickness/2
    ];

    boardSize = [
        c.boardMax-c.boardMin;
        boardThickness
    ];

    %% Initial cube center

    cubeInitial = p1 + ...
        (c.cubeWidth/2+c.radius)*u;

    cubeInitial(3) = ...
        c.boardZ+c.cubeHeight/2;

    cubeCurrent = cubeInitial + ...
        cubeDisplacement*u;

    cubeSize = [
        c.cubeWidth;
        c.cubeWidth;
        c.cubeHeight
    ];

    %% Wall -- illustrative dimensions

    wallThickness = 0.025;

    wallHeight = 0.40;

    wallCenter = [
        (c.boardMin(1)+c.boardMax(1))/2;
        c.boardMax(2)+wallThickness/2;
        c.boardZ+wallHeight/2
    ];

    wallSize = [
        c.boardMax(1)-c.boardMin(1);
        wallThickness;
        wallHeight
    ];

    %% Create markers

    markers = [];

    %% Marker 1: Table / board

    markers = appendMarker(markers, ...
        makeMarker( ...
        'base_link',1,1, ...
        boardCenter,boardSize, ...
        [0.55 0.55 0.60 1.0]));

    %% Marker 2: Current cube

    markers = appendMarker(markers, ...
        makeMarker( ...
        'base_link',2,1, ...
        cubeCurrent,cubeSize, ...
        [1.0 0.45 0.05 0.90]));

    %% Marker 3: Wall

    markers = appendMarker(markers, ...
        makeMarker( ...
        'base_link',3,1, ...
        wallCenter,wallSize, ...
        [0.65 0.70 0.75 0.30]));

    %% Marker 4: Original cube position

    markers = appendMarker(markers, ...
        makeMarker( ...
        'base_link',4,1, ...
        cubeInitial,cubeSize, ...
        [0.10 0.85 0.20 0.18]));

    %% Marker 5: Pen shaft
    % Nominal shaft attached to tool0.

    tipPosition = c.gtc(1:3,4);

    penAxis = c.gtc(1:3,3);

    shaftLength = ...
        c.gtc(3,4)-c.holderHeight-c.tipLength;

    shaftLength = max(shaftLength,0.001);

    shaftCenter = tipPosition - ...
        penAxis*(c.tipLength+shaftLength/2);

    shaftSize = [
        2*c.radius;
        2*c.radius;
        shaftLength
    ];

    m = makeMarker( ...
        'tool0',5,3, ...
        shaftCenter,shaftSize, ...
        [0.10 0.35 0.95 1.0]);

    m.frame_locked = true;

    m = setOrientation(m,c.gtc(1:3,1:3));

    markers = appendMarker(markers,m);

    %% Marker 6: Pen tip

    tipCenter = tipPosition - ...
        penAxis*c.tipLength/2;

    m = makeMarker( ...
        'tool0',6,3, ...
        tipCenter, ...
        [c.radius;c.radius;c.tipLength], ...
        [0.95 0.10 0.10 1.0]);

    m.frame_locked = true;

    m = setOrientation(m,c.gtc(1:3,1:3));

    markers = appendMarker(markers,m);

    %% Marker 7: Nominal holder envelope
    % Illustrative only. Not a collision model.

    holderCenter = [
        0;
        0;
        c.holderHeight/2
    ];

    holderSize = [
        0.10;
        0.07;
        c.holderHeight
    ];

    m = makeMarker( ...
        'tool0',7,1, ...
        holderCenter,holderSize, ...
        [0.25 0.25 0.30 0.65]);

    m.frame_locked = true;

    markers = appendMarker(markers,m);

    %% Marker 8: Push direction

    arrowStart = cubeInitial;

    arrowStart(3) = ...
        c.boardZ+c.cubeHeight+0.025;

    arrowCenter = arrowStart + ...
        c.distance*u/2;

    m = makeMarker( ...
        'base_link',8,0, ...
        arrowCenter, ...
        [c.distance;0.008;0.012], ...
        [0.10 0.90 0.20 1.0]);

    yaw = atan2(u(2),u(1));

    m.pose.orientation.z = sin(yaw/2);

    m.pose.orientation.w = cos(yaw/2);

    markers = appendMarker(markers,m);

    %% Marker 9: Environment label

    labelPosition = cubeCurrent;

    labelPosition(3) = ...
        c.boardZ+c.cubeHeight+0.065;

    m = makeMarker( ...
        'base_link',9,9, ...
        labelPosition, ...
        [0;0;0.025], ...
        [1 1 1 1]);

    m.text = sprintf( ...
        'Cube: %.1f mm (illustrative)', ...
        cubeDisplacement*1000);

    markers = appendMarker(markers,m);

    %% Publish all markers

    msg = ros2message('visualization_msgs/MarkerArray');

    msg.markers = markers;

    for k = 1:3

        send(pub,msg);

        pause(0.1);

    end

    fprintf('\nRViz scene published.\n');

    fprintf('Topic: /finalpush/scene\n');

    fprintf('No robot motion commands sent.\n');

end


%% ==========================================
% Create one visualization marker
% ===========================================

function m = makeMarker(frame,id,type,p,s,color)

    m = ros2message('visualization_msgs/Marker');

    m.header.frame_id = frame;

    % Zero timestamp requests latest available transform.

    m.header.stamp.sec = int32(0);

    m.header.stamp.nanosec = uint32(0);

    m.ns = 'FinalPush';

    m.id = int32(id);

    m.type = int32(type);

    m.action = int32(0);

    %% Position

    m.pose.position.x = double(p(1));

    m.pose.position.y = double(p(2));

    m.pose.position.z = double(p(3));

    %% Default orientation

    m.pose.orientation.x = 0;

    m.pose.orientation.y = 0;

    m.pose.orientation.z = 0;

    m.pose.orientation.w = 1;

    %% Dimensions

    m.scale.x = double(s(1));

    m.scale.y = double(s(2));

    m.scale.z = double(s(3));

    %% Appearance

    m.color.r = single(color(1));

    m.color.g = single(color(2));

    m.color.b = single(color(3));

    m.color.a = single(color(4));

    %% Keep marker visible

    m.lifetime.sec = int32(0);

    m.lifetime.nanosec = uint32(0);

    m.frame_locked = false;

end


%% ==========================================
% Set marker orientation
% ===========================================

function m = setOrientation(m,R)

    quat = rotm2quat(R);

    m.pose.orientation.w = quat(1);

    m.pose.orientation.x = quat(2);

    m.pose.orientation.y = quat(3);

    m.pose.orientation.z = quat(4);

end


%% ==========================================
% Append marker
% ===========================================

function markers = appendMarker(markers,m)

    if isempty(markers)

        markers = m;

    else

        markers(end+1) = m;

    end

end