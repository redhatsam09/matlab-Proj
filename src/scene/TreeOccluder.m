classdef TreeOccluder
    %TREEOCCLUDER Factory and geometry helpers for roadside tree occluders.
    %   Required fields: position [x,y,z], canopyRadius, trunkRadius, trunkHeight, opacity.

    methods (Static)
        function tree = create(varargin)
            %CREATE Construct a validated tree occluder struct.
            if nargin == 1 && isstruct(varargin{1})
                opts = varargin{1};
            else
                opts = struct(varargin{:});
            end

            pos = double(TreeOccluder.getOpt(opts, 'position', [-45.0, -4.4, 0]));
            pos = reshape(pos, 1, 3);

            canopyRadius = double(TreeOccluder.getOpt(opts, 'canopyRadius', 2.65));
            trunkRadius = double(TreeOccluder.getOpt(opts, 'trunkRadius', 0.26));
            trunkHeight = double(TreeOccluder.getOpt(opts, 'trunkHeight', 2.15));
            opacity = min(1.0, max(0.0, double(TreeOccluder.getOpt(opts, 'opacity', 0.78))));

            tree = struct( ...
                'id', double(TreeOccluder.getOpt(opts, 'id', 1)), ...
                'position', pos, ...
                'canopyRadius', canopyRadius, ...
                'trunkRadius', trunkRadius, ...
                'trunkHeight', trunkHeight, ...
                'opacity', opacity, ...
                'seed', double(TreeOccluder.getOpt(opts, 'seed', 101)));
        end

        function trees = createPreset(level)
            %CREATEPRESET Return preset array of roadside trees ('none'|'baseline'|'partial'|'heavy').
            if nargin < 1 || isempty(level)
                level = 'baseline';
            end
            level = lower(char(level));

            switch level
                case 'none'
                    trees = repmat(TreeOccluder.create(), 1, 0);

                case 'baseline'
                    % Sidewalk trees well outside ego line-of-sight to primary light
                    trees = [ ...
                        TreeOccluder.create('id', 1, 'position', [-68.0, -7.2, 0], 'canopyRadius', 2.4, 'trunkRadius', 0.24, 'trunkHeight', 2.3, 'opacity', 0.80, 'seed', 11), ...
                        TreeOccluder.create('id', 2, 'position', [-53.0, -7.2, 0], 'canopyRadius', 2.5, 'trunkRadius', 0.25, 'trunkHeight', 2.4, 'opacity', 0.80, 'seed', 22), ...
                        TreeOccluder.create('id', 3, 'position', [-39.0, -7.0, 0], 'canopyRadius', 2.4, 'trunkRadius', 0.24, 'trunkHeight', 2.3, 'opacity', 0.80, 'seed', 33) ...
                    ];

                case 'partial'
                    % Overhanging south-curb trees partially occluding the primary light during approach
                    trees = [ ...
                        TreeOccluder.create('id', 1, 'position', [-68.0, -7.2, 0], 'canopyRadius', 2.4, 'trunkRadius', 0.24, 'trunkHeight', 2.3, 'opacity', 0.80, 'seed', 11), ...
                        TreeOccluder.create('id', 2, 'position', [-48.0, -4.22, 0], 'canopyRadius', 2.65, 'trunkRadius', 0.25, 'trunkHeight', 1.85, 'opacity', 0.56, 'seed', 44), ...
                        TreeOccluder.create('id', 3, 'position', [-34.0, -4.22, 0], 'canopyRadius', 2.60, 'trunkRadius', 0.24, 'trunkHeight', 1.95, 'opacity', 0.54, 'seed', 55) ...
                    ];

                case 'heavy'
                    % Dense overhanging canopies creating heavy occlusion bands during approach
                    trees = [ ...
                        TreeOccluder.create('id', 1, 'position', [-62.0, -3.95, 0], 'canopyRadius', 2.95, 'trunkRadius', 0.28, 'trunkHeight', 2.00, 'opacity', 0.88, 'seed', 66), ...
                        TreeOccluder.create('id', 2, 'position', [-48.0, -3.95, 0], 'canopyRadius', 3.05, 'trunkRadius', 0.29, 'trunkHeight', 2.00, 'opacity', 0.90, 'seed', 77), ...
                        TreeOccluder.create('id', 3, 'position', [-36.0, -4.05, 0], 'canopyRadius', 2.95, 'trunkRadius', 0.27, 'trunkHeight', 2.05, 'opacity', 0.86, 'seed', 88) ...
                    ];

                otherwise
                    error('TreeOccluder:UnknownPreset', 'Unknown tree preset: %s', level);
            end
        end

        function canopyCenter = getCanopyCenter(tree)
            %GETCANOPYCENTER World [x,y,z] center of the foliage crown.
            canopyCenter = tree.position + [0, 0, tree.trunkHeight + 0.62 * tree.canopyRadius];
        end

        function blobs = getCanopySubSpheres(tree)
            %GETCANOPYSUBSPHERES Deterministic multi-lobe 3D spheres [cx, cy, cz, radius] for foliage.
            c = TreeOccluder.getCanopyCenter(tree);
            r = tree.canopyRadius;
            % Main central core + 6 asymmetric foliage lobes for natural leaf gaps
            offsets = [ ...
                 0.00,  0.00,  0.00, 0.78; ...
                 0.36,  0.22,  0.14, 0.56; ...
                -0.34,  0.28,  0.10, 0.54; ...
                 0.20, -0.35,  0.18, 0.55; ...
                -0.28, -0.30, -0.12, 0.52; ...
                 0.05,  0.08,  0.42, 0.50; ...
                 0.12,  0.34, -0.18, 0.48 ...
            ];
            ang = mod(tree.seed * 47.3, 360);
            ca = cosd(ang); sa = sind(ang);
            rotX = offsets(:,1) * ca - offsets(:,2) * sa;
            rotY = offsets(:,1) * sa + offsets(:,2) * ca;
            blobs = [c(1) + r * rotX, c(2) + r * rotY, c(3) + r * offsets(:,3), r * offsets(:,4)];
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
