classdef TrafficLightRig
    %TRAFFICLIGHTRIG Factory and geometry helpers for 3D intersection traffic lights.
    %   Coordinates follow right-handed world meters (+X East/forward, +Y North/left, +Z up).
    %   Traffic light states: 0=Unknown, 1=Green, 2=Yellow, 3=Red.
    %   yawDeg: approach lane direction in degrees (0 controls +X traffic and faces -X;
    %           90 controls +Y traffic and faces -Y).

    methods (Static)
        function tl = create(varargin)
            %CREATE Construct a single traffic light rig struct with validated fields.
            if nargin == 1 && isstruct(varargin{1})
                opts = varargin{1};
            else
                opts = struct(varargin{:});
            end

            mountType = TrafficLightRig.getOpt(opts, 'mountType', 'hanging_vertical');
            mountType = char(mountType);
            validMounts = {'hanging_horizontal', 'hanging_vertical', 'pole_vertical'};
            if ~ismember(mountType, validMounts)
                error('TrafficLightRig:InvalidMount', ...
                    'mountType must be hanging_horizontal, hanging_vertical, or pole_vertical.');
            end

            if strcmp(mountType, 'hanging_horizontal')
                defaultHousing = [0.36, 1.32, 0.46];
            else
                defaultHousing = [0.36, 0.46, 1.32];
            end

            pos = double(TrafficLightRig.getOpt(opts, 'position', [-11.2, -1.9, 4.95]));
            pos = reshape(pos, 1, 3);

            stopLine = double(TrafficLightRig.getOpt(opts, 'stopLinePos', [-31.2, pos(2), 0]));
            stopLine = reshape(stopLine, 1, 3);
            stopLine(3) = 0;

            yawDeg = double(TrafficLightRig.getOpt(opts, 'yawDeg', 0));
            housingSize = double(TrafficLightRig.getOpt(opts, 'housingSize', defaultHousing));
            housingSize = reshape(housingSize, 1, 3);

            bulbRadius = double(TrafficLightRig.getOpt(opts, 'bulbRadius', 0.145));
            state = double(TrafficLightRig.getOpt(opts, 'state', 3));
            if ~ismember(state, [1, 2, 3])
                error('TrafficLightRig:InvalidState', 'Traffic light state must be 1 (Green), 2 (Yellow), or 3 (Red).');
            end

            isPrimary = logical(TrafficLightRig.getOpt(opts, 'isPrimaryForEgo', true));
            id = double(TrafficLightRig.getOpt(opts, 'id', 1));

            if strcmp(mountType, 'pole_vertical')
                defaultPoleBase = [pos(1), pos(2), 0];
            else
                [~, leftDir] = TrafficLightRig.getAxes(yawDeg);
                defaultPoleBase = [pos(1), pos(2), 0] - 4.3 * leftDir;
                defaultPoleBase(3) = 0;
            end
            poleBase = double(TrafficLightRig.getOpt(opts, 'poleBasePos', defaultPoleBase));
            poleBase = reshape(poleBase, 1, 3);
            poleBase(3) = 0;

            tl = struct( ...
                'id', id, ...
                'mountType', mountType, ...
                'position', pos, ...
                'stopLinePos', stopLine, ...
                'yawDeg', yawDeg, ...
                'housingSize', housingSize, ...
                'bulbRadius', bulbRadius, ...
                'state', state, ...
                'isPrimaryForEgo', isPrimary, ...
                'poleBasePos', poleBase, ...
                'poleRadius', double(TrafficLightRig.getOpt(opts, 'poleRadius', 0.14)));
        end

        function lights = buildIntersection(mode, initialPrimaryState)
            %BUILDINTERSECTION Create a multi-light US City Block intersection configuration.
            if nargin < 1 || isempty(mode)
                mode = 'hanging_vertical';
            end
            if nargin < 2 || isempty(initialPrimaryState)
                initialPrimaryState = 3;
            end
            mode = lower(char(mode));
            crossState = TrafficLightRig.getConflictingState(initialPrimaryState);

            switch mode
                case {'baseline', 'hanging_vertical'}
                    l1 = TrafficLightRig.create( ...
                        'id', 1, 'mountType', 'hanging_vertical', ...
                        'position', [-11.2, -1.9, 4.95], ...
                        'stopLinePos', [-31.2, -1.9, 0], ...
                        'yawDeg', 0, 'state', initialPrimaryState, ...
                        'isPrimaryForEgo', true, 'poleBasePos', [-11.2, -6.2, 0]);
                    l2 = TrafficLightRig.create( ...
                        'id', 2, 'mountType', 'hanging_vertical', ...
                        'position', [-17.5, 6.2, 4.95], ...
                        'stopLinePos', [-17.5, -9.0, 0], ...
                        'yawDeg', 90, 'state', crossState, ...
                        'isPrimaryForEgo', false, 'poleBasePos', [-12.5, 6.2, 0]);
                    lights = [l1, l2];

                case 'hanging_horizontal'
                    l1 = TrafficLightRig.create( ...
                        'id', 1, 'mountType', 'hanging_horizontal', ...
                        'position', [-11.2, -1.9, 4.95], ...
                        'stopLinePos', [-31.2, -1.9, 0], ...
                        'yawDeg', 0, 'state', initialPrimaryState, ...
                        'isPrimaryForEgo', true, 'poleBasePos', [-11.2, -6.2, 0]);
                    l2 = TrafficLightRig.create( ...
                        'id', 2, 'mountType', 'hanging_horizontal', ...
                        'position', [-17.5, 6.2, 4.95], ...
                        'stopLinePos', [-17.5, -9.0, 0], ...
                        'yawDeg', 90, 'state', crossState, ...
                        'isPrimaryForEgo', false, 'poleBasePos', [-12.5, 6.2, 0]);
                    lights = [l1, l2];

                case {'pole_mounted', 'pole_vertical'}
                    l1 = TrafficLightRig.create( ...
                        'id', 1, 'mountType', 'pole_vertical', ...
                        'position', [-11.5, -4.6, 3.25], ...
                        'stopLinePos', [-31.2, -1.9, 0], ...
                        'yawDeg', 0, 'state', initialPrimaryState, ...
                        'isPrimaryForEgo', true, 'poleBasePos', [-11.5, -4.6, 0]);
                    l2 = TrafficLightRig.create( ...
                        'id', 2, 'mountType', 'pole_vertical', ...
                        'position', [-14.2, 6.0, 3.25], ...
                        'stopLinePos', [-17.5, -9.0, 0], ...
                        'yawDeg', 90, 'state', crossState, ...
                        'isPrimaryForEgo', false, 'poleBasePos', [-14.2, 6.0, 0]);
                    lights = [l1, l2];

                case 'multi_orientation'
                    l1 = TrafficLightRig.create( ...
                        'id', 1, 'mountType', 'hanging_horizontal', ...
                        'position', [-11.2, -1.9, 4.95], ...
                        'stopLinePos', [-31.2, -1.9, 0], ...
                        'yawDeg', 0, 'state', initialPrimaryState, ...
                        'isPrimaryForEgo', true, 'poleBasePos', [-11.2, -6.2, 0]);
                    l2 = TrafficLightRig.create( ...
                        'id', 2, 'mountType', 'pole_vertical', ...
                        'position', [-11.5, -4.6, 3.25], ...
                        'stopLinePos', [-31.2, -1.9, 0], ...
                        'yawDeg', 0, 'state', initialPrimaryState, ...
                        'isPrimaryForEgo', false, 'poleBasePos', [-11.5, -4.6, 0]);
                    l3 = TrafficLightRig.create( ...
                        'id', 3, 'mountType', 'hanging_vertical', ...
                        'position', [-11.2, 2.2, 4.95], ...
                        'stopLinePos', [-29.0, 1.9, 0], ...
                        'yawDeg', 35, 'state', crossState, ...
                        'isPrimaryForEgo', false, 'poleBasePos', [-11.2, 6.2, 0]);
                    l4 = TrafficLightRig.create( ...
                        'id', 4, 'mountType', 'pole_vertical', ...
                        'position', [-26.5, -6.2, 3.25], ...
                        'stopLinePos', [-23.5, 9.0, 0], ...
                        'yawDeg', -90, 'state', crossState, ...
                        'isPrimaryForEgo', false, 'poleBasePos', [-26.5, -6.2, 0]);
                    lights = [l1, l2, l3, l4];

                otherwise
                    error('TrafficLightRig:UnknownMode', 'Unknown intersection light mode: %s', mode);
            end
        end

        function [forwardDir, leftDir, upDir] = getAxes(yawDeg)
            %GETAXES Orthonormal world axes for a traffic light with approach direction yawDeg.
            %   forwardDir: traffic travel direction (+X for yawDeg=0). Front lens faces -forwardDir.
            %   leftDir: driver's left when facing the front lens (+Y for yawDeg=0).
            c = cosd(yawDeg);
            s = sind(yawDeg);
            forwardDir = [c, s, 0];
            leftDir = [-s, c, 0];
            upDir = [0, 0, 1];
        end

        function centers = getBulbWorldCenters(tl)
            %GETBULBWORLDCENTERS Return 3x3 world coordinates [Red; Yellow; Green] on front face.
            [forwardDir, leftDir, upDir] = TrafficLightRig.getAxes(tl.yawDeg);
            depth = tl.housingSize(1);
            frontCenter = tl.position - (0.5 * depth + 0.01) * forwardDir;

            if strcmp(tl.mountType, 'hanging_horizontal')
                spacing = max(0.32, tl.housingSize(2) * 0.285);
                % US standard horizontal order (driver viewing front): Red left, Yellow mid, Green right
                offsets = [+spacing; 0; -spacing];
                centers = frontCenter + offsets * leftDir;
            else
                spacing = max(0.32, tl.housingSize(3) * 0.285);
                % Vertical order: Red top, Yellow mid, Green bottom
                offsets = [+spacing; 0; -spacing];
                centers = frontCenter + offsets * upDir;
            end
        end

        function [verts, faces, faceNormals] = getHousingBox(tl)
            %GETHOUSINGBOX Return 8x3 box vertices, 6x4 quad face indices, and 6x3 outward normals.
            [forwardDir, leftDir, upDir] = TrafficLightRig.getAxes(tl.yawDeg);
            hd = 0.5 * tl.housingSize(1);
            hw = 0.5 * tl.housingSize(2);
            hh = 0.5 * tl.housingSize(3);

            signs = [-1 -1 -1;
                     -1  1 -1;
                     -1  1  1;
                     -1 -1  1;
                      1 -1 -1;
                      1  1 -1;
                      1  1  1;
                      1 -1  1];
            verts = tl.position + ...
                signs(:,1) * (hd * forwardDir) + ...
                signs(:,2) * (hw * leftDir) + ...
                signs(:,3) * (hh * upDir);

            % Face 1 is front (-forwardDir), Face 2 is back (+forwardDir)
            faces = [1 2 3 4;
                     5 8 7 6;
                     1 4 8 5;
                     2 6 7 3;
                     4 3 7 8;
                     1 5 6 2];
            faceNormals = [-forwardDir;
                            forwardDir;
                           -leftDir;
                            leftDir;
                            upDir;
                           -upDir];
        end

        function state = getScheduleState(schedule, simTime)
            %GETSCHEDULESTATE Evaluate 3-phase traffic signal state at simTime seconds.
            gDur = max(0.1, double(schedule.greenDur));
            yDur = max(0.1, double(schedule.yellowDur));
            rDur = max(0.1, double(schedule.redDur));
            cycle = gDur + yDur + rDur;

            initState = double(schedule.initialState);
            switch initState
                case 1
                    offset = 0;
                case 2
                    offset = gDur;
                otherwise
                    offset = gDur + yDur;
            end

            tMod = mod(max(0, double(simTime)) + offset, cycle);
            if tMod < gDur
                state = 1;
            elseif tMod < (gDur + yDur)
                state = 2;
            else
                state = 3;
            end
        end

        function crossState = getConflictingState(primaryState)
            %GETCONFLICTINGSTATE Interlocked opposing signal state (Red when primary Green/Yellow).
            if primaryState == 3
                crossState = 1;
            else
                crossState = 3;
            end
        end
    end

    methods (Static, Access = private)
        function val = getOpt(opts, fieldName, defaultVal)
            if isstruct(opts) && isfield(opts, fieldName) && ~isempty(opts.(fieldName))
                val = opts.(fieldName);
            else
                val = defaultVal;
            end
        end
    end
end
