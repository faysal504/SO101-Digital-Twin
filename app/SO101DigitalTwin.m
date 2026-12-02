classdef SO101DigitalTwin < handle
    %SO101DIGITALTWIN  Interactive digital twin of your SO-101 robot arm.
    %
    %   app = SO101DigitalTwin()          load (or build) the model and open the window
    %   app = SO101DigitalTwin(model)
    %
    %   Scripting (all units: degrees and millimetres):
    %     app.setJoints([q1 q2 q3 q4 q5])        joint angles, degrees
    %     app.setJoints([q1 q2 q3 q4 q5], g)     ... and gripper opening (mm)
    %     [ok, msg] = app.moveTo([x y z])        Cartesian move, automatic approach angle
    %     [ok, msg] = app.moveTo([x y z], pitch) fixed approach angle (deg below horizontal)
    %     s = app.state()                        joints, TCP position, distance, orientation
    %
    %   Mode 1 (joint space): every joint has a slider and a number box, limited
    %   to the official SO-101 joint range.  Mode 2 (Cartesian): type an X, Y, Z
    %   target or jog the gripper; the analytic IK solver finds joint angles
    %   that respect the limits and do not hit the table or the base.

    properties (SetAccess = private)
        Model                   % model struct (so101_build_model)
        Kin                     % IK parameters (so101_kin)
        Q = zeros(1, 6)         % [q1..q5 (rad), gripper opening (mm)]
        Fig                     % uifigure
    end
    properties (Access = private)
        Ax
        LinkTf
        TcpTf
        FrameObjs = gobjects(0)
        LabelObjs = gobjects(0)
        TableObj
        WorkspaceObj
        JSlider
        JEdit
        JInfo
        Read = struct()
        CollisionLbl
        CartEdit
        PitchDrop
        PitchEdit
        StepDrop
        CartMsg
        ChkFrames
        ChkLabels
        ChkTable
        ChkBlock
        Tabs
        Busy = false
        StopAnim = false
        % mouse interaction
        ChkMouse                % "Mouse moves robot"
        HintLbl                 % one-line help / live value under the 3-D view
        Drag = []               % state of the current mouse drag ([] = none)
        InMotion = false        % re-entrancy guard for mouse-move events
        HoverK = -1             % link under the mouse (for the hint)
        LastUI = uint64(0)      % time of the last read-out update (throttled while dragging)
    end

    methods
        function app = SO101DigitalTwin(model)
            if nargin < 1 || isempty(model), model = so101_load_model(); end
            app.Model = model;
            app.Kin = so101_kin(model);
            app.Q = model.home;
            app.buildUI();
            app.buildScene();
            app.refresh(true);
            app.Fig.UserData = app;
        end

        % ------------------------------------------------------- public API
        function setJoints(app, qdeg, g)
            q = app.Q; q(1:5) = deg2rad(qdeg(1:5));
            if nargin >= 3, q(6) = g; end
            q = app.clampQ(q);
            app.Q = q; app.refresh(true);
        end

        function [ok, msg] = moveTo(app, xyz, pitchDeg)
            opts.q0 = app.Q;
            if nargin < 3 || isempty(pitchDeg), opts.pitch = NaN; else, opts.pitch = deg2rad(pitchDeg); end
            [q, info] = so101_ik(app.Model, xyz, opts);
            ok = info.reachable; msg = info.message;
            for k = 1:3, app.CartEdit(k).Value = xyz(k); end
            app.showCartMessage(ok, msg, info, xyz);
            if ok, app.animateTo(q, 0.6); end
        end

        function s = state(app)
            [T, Tt] = so101_fk(app.Model, app.Q);
            p = Tt(1:3, 4)';
            s.jointsDeg = rad2deg(app.Q(1:5));
            s.gripperOpening_mm = app.Q(6);
            s.tcp_mm = p;
            s.distance_mm = norm(p);
            s.yawPitchRollDeg = rad2deg(gripperYPR(Tt(1:3, 1:3)));
            s.approachVector = Tt(1:3, 3)';
            s.approachPitchDeg = rad2deg(so101_pitch(app.Kin, app.Q));
            s.T_tcp = Tt;
            s.collision = so101_collision(app.Model, app.Q, T);
        end

        function selectTab(app, i)
            app.Tabs.SelectedTab = app.Tabs.Children(i);
            drawnow
        end

        function sweepJoints(app)
            % Phase-4 check: move every joint, one at a time, through the part of its
            % range that is free of collisions (starting from the home pose).
            home = app.Model.home; home(6) = app.Q(6);
            app.runPath(app.Q, home, 0.8);
            for j = 1:6
                if app.StopAnim, return; end
                if j <= 5, lim = app.Model.joint(j).lim; else, lim = app.Model.gripper.lim; end
                v = linspace(lim(1), lim(2), 81); free = true(size(v));
                for k = 1:numel(v)
                    q = home; q(j) = v(k); free(k) = ~so101_collision(app.Model, q).any;
                end
                [~, i0] = min(abs(v - home(j)));
                a = i0; while a > 1 && free(a - 1), a = a - 1; end
                b = i0; while b < numel(v) && free(b + 1), b = b + 1; end
                qa = home; qa(j) = v(a); qb = home; qb(j) = v(b);
                app.runPath(app.Q, qa, 1.0); if app.StopAnim, return; end
                app.runPath(app.Q, qb, 2.0); if app.StopAnim, return; end
                app.runPath(app.Q, home, 1.0);
            end
        end

        function delete(app)
            if ~isempty(app.Fig) && isvalid(app.Fig), delete(app.Fig); end
        end
    end

    methods (Hidden)
        % Mouse-drag entry points (also used by tests/so101_test_mouse.m)
        function beginDrag(app, k, selType, P0, d0)
            % Start a drag on link k. selType: 'normal' (left button), 'extend' (Shift),
            % 'alt' (right button / Ctrl). P0 = pressed 3-D point, d0 = viewing direction.
            app.StopAnim = true;
            P0 = P0(:); d0 = d0(:) / norm(d0);
            if k == 1
                app.startViewDrag();
            elseif k >= 6
                switch selType
                    case 'extend', app.startJointDrag(5, P0, d0);   % wrist roll
                    case 'alt',    app.startGripDrag(P0, d0);       % open / close
                    otherwise,     app.startTcpDrag(P0, d0);        % move the gripper (IK)
                end
            else
                app.startJointDrag(k - 1, P0, d0);                  % link k is moved by joint k-1
            end
            try, app.Fig.Pointer = 'hand'; catch, end %#ok<NOCOM>
        end

        function dragStep(app, F, B)
            % One mouse-move step. F, B: two points on the mouse ray (rows of axes CurrentPoint).
            if isempty(app.Drag), return; end
            switch app.Drag.mode
                case 'joint', app.dragJoint(F(:), B(:));
                case 'tcp',   app.dragTcp(F(:), B(:));
                case 'grip',  app.dragGrip(F(:), B(:));
            end
        end

        function s = hintText(app)
            % text currently shown under the 3-D view (for tests)
            s = app.HintLbl.Text;
        end

        function endDrag(app)
            if isempty(app.Drag), return; end
            wasView = strcmp(app.Drag.mode, 'view');
            app.Drag = [];
            try, app.Fig.Pointer = 'arrow'; catch, end %#ok<NOCOM>
            app.HoverK = -1;
            if ~wasView, app.refresh(true); end      % final, unthrottled update of every number
        end
    end

    methods (Access = private)
        % ============================================================ UI
        function buildUI(app)
            app.Fig = uifigure('Name', 'SO-101 Digital Twin', 'Position', [40 40 1520 900], ...
                'Color', [0.96 0.96 0.97], 'CloseRequestFcn', @(~, ~) app.onClose());
            g = uigridlayout(app.Fig, [1 2], 'ColumnWidth', {'1x', 500}, 'Padding', [6 6 6 6], 'ColumnSpacing', 8);
            % left: 3-D view, mouse hint and view controls
            left = uigridlayout(g, [3 1], 'RowHeight', {'1x', 32, 30}, 'Padding', [0 0 0 0], 'RowSpacing', 3);
            app.Ax = uiaxes(left); app.Ax.Layout.Row = 1;
            app.HintLbl = uilabel(left, 'Text', '', 'FontColor', [0.15 0.25 0.55], 'FontWeight', 'bold', ...
                'FontSize', 11, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            app.HintLbl.Layout.Row = 2;
            bar = uigridlayout(left, [1 11], 'ColumnWidth', {44 44 44 44 132 68 60 54 86 80 '1x'}, 'Padding', [0 0 0 0], 'ColumnSpacing', 4);
            bar.Layout.Row = 3;
            app.ChkMouse = uicheckbox(bar, 'Text', 'Mouse moves robot', 'Value', true, 'ValueChangedFcn', @(~, ~) app.applyMouseMode());
            app.ChkMouse.Layout.Column = 5;
            views = {'Iso', 'Front', 'Side', 'Top'};
            for i = 1:4
                b = uibutton(bar, 'Text', views{i}, 'ButtonPushedFcn', @(~, ~) app.setView(lower(views{i})));
                b.Layout.Column = i;
            end
            app.ChkFrames = uicheckbox(bar, 'Text', 'Frames', 'Value', true, 'ValueChangedFcn', @(~, ~) app.applyVisibility());
            app.ChkFrames.Layout.Column = 6;
            app.ChkLabels = uicheckbox(bar, 'Text', 'Labels', 'Value', true, 'ValueChangedFcn', @(~, ~) app.applyVisibility());
            app.ChkLabels.Layout.Column = 7;
            app.ChkTable = uicheckbox(bar, 'Text', 'Table', 'Value', true, 'ValueChangedFcn', @(~, ~) app.applyVisibility());
            app.ChkTable.Layout.Column = 8;
            b = uibutton(bar, 'Text', 'Workspace', 'Tooltip', 'Show / hide every point the gripper can reach', ...
                'ButtonPushedFcn', @(~, ~) app.toggleWorkspace()); b.Layout.Column = 9;
            b = uibutton(bar, 'Text', 'Reset view', 'ButtonPushedFcn', @(~, ~) app.setView('iso')); b.Layout.Column = 10;

            % right: control tabs, read-out, buttons
            right = uigridlayout(g, [3 1], 'RowHeight', {'1x', 204, 30}, 'Padding', [0 0 0 0], 'RowSpacing', 5);
            tabs = uitabgroup(right); tabs.Layout.Row = 1; app.Tabs = tabs;
            app.buildJointTab(uitab(tabs, 'Title', 'Mode 1: Joint space'));
            app.buildCartTab(uitab(tabs, 'Title', 'Mode 2: Cartesian (IK)'));
            app.buildInfoTab(uitab(tabs, 'Title', 'Model info'));
            app.buildReadout(right);
            bb = uigridlayout(right, [1 5], 'ColumnWidth', {'1x', '1x', '1x', 50, 112}, 'Padding', [0 0 0 0], 'ColumnSpacing', 5);
            bb.Layout.Row = 3;
            uibutton(bb, 'Text', 'Home (zero pose)', 'ButtonPushedFcn', @(~, ~) app.goHome());
            uibutton(bb, 'Text', 'Random pose', 'ButtonPushedFcn', @(~, ~) app.randomPose());
            uibutton(bb, 'Text', 'Sweep all joints', 'ButtonPushedFcn', @(~, ~) app.sweepJoints());
            uibutton(bb, 'Text', 'Stop', 'ButtonPushedFcn', @(~, ~) app.stopMotion());
            app.ChkBlock = uicheckbox(bb, 'Text', 'Block collisions', 'Value', true);
            % mouse: press / move / release anywhere in the window
            app.Fig.WindowButtonDownFcn = @(~, evt) app.onFigDown(evt);
            app.Fig.WindowButtonMotionFcn = @(~, evt) app.onFigMotion(evt);
            app.Fig.WindowButtonUpFcn = @(~, ~) app.onFigUp();
        end

        function buildJointTab(app, tab)
            tab.Scrollable = 'on';
            gl = uigridlayout(tab, [7 1], 'RowHeight', [repmat({60}, 1, 6), {34}], 'Padding', [8 5 8 2], 'RowSpacing', 3);
            app.JSlider = gobjects(1, 6); app.JEdit = gobjects(1, 6); app.JInfo = gobjects(1, 6);
            for j = 1:6
                [lim, unit, ttl] = app.jointUiInfo(j);
                p = uipanel(gl, 'Title', ttl, 'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
                pg = uigridlayout(p, [2 4], 'RowHeight', {20, 14}, 'ColumnWidth', {52, '1x', 52, 78}, ...
                    'Padding', [6 1 6 1], 'RowSpacing', 1, 'ColumnSpacing', 6, 'BackgroundColor', [1 1 1]);
                l1 = uilabel(pg, 'Text', sprintf('%.1f', lim(1)), 'HorizontalAlignment', 'right', 'FontColor', [0.45 0.45 0.45]);
                l1.Layout.Row = 1; l1.Layout.Column = 1;
                s = uislider(pg, 'Limits', lim, 'Value', 0, 'MajorTicks', [], 'MinorTicks', [], ...
                    'ValueChangingFcn', @(~, e) app.onJoint(j, e.Value, 'slider'), ...
                    'ValueChangedFcn', @(src, ~) app.onJoint(j, src.Value, 'sliderEnd'));
                s.Layout.Row = 1; s.Layout.Column = 2;
                l2 = uilabel(pg, 'Text', sprintf('%.1f', lim(2)), 'FontColor', [0.45 0.45 0.45]);
                l2.Layout.Row = 1; l2.Layout.Column = 3;
                ed = uieditfield(pg, 'numeric', 'Limits', lim, 'ValueDisplayFormat', ['%.1f ' unit], ...
                    'ValueChangedFcn', @(src, ~) app.onJoint(j, src.Value, 'edit'));
                ed.Layout.Row = 1; ed.Layout.Column = 4;
                info = uilabel(pg, 'Text', '', 'FontSize', 10, 'FontColor', [0.25 0.25 0.3]);
                info.Layout.Row = 2; info.Layout.Column = [1 4];
                app.JSlider(j) = s; app.JEdit(j) = ed; app.JInfo(j) = info;
            end
            h = uilabel(gl, 'WordWrap', 'on', 'FontColor', [0.4 0.4 0.4], 'FontSize', 10, 'VerticalAlignment', 'top', 'Text', ...
                ['Drag a slider or type a value. Every joint is limited to the official SO-101 range. ' ...
                 'With "Block collisions" on, a move that would hit the table or the base is refused.']);
            h.Layout.Row = 7;
        end

        function buildCartTab(app, tab)
            gl = uigridlayout(tab, [8 1], 'RowHeight', {36, 30, 30, 30, 26, 64, '1x', 40}, 'Padding', [10 10 10 8], 'RowSpacing', 8);
            t = uilabel(gl, 'WordWrap', 'on', 'Text', 'Target position of the gripper centre point (TCP), in mm, in the base frame:');
            t.Layout.Row = 1;
            xyz = uigridlayout(gl, [1 6], 'ColumnWidth', {20, '1x', 20, '1x', 20, '1x'}, 'Padding', [0 0 0 0]);
            xyz.Layout.Row = 2;
            lab = 'XYZ'; app.CartEdit = gobjects(1, 3);
            for k = 1:3
                uilabel(xyz, 'Text', lab(k), 'FontWeight', 'bold', 'HorizontalAlignment', 'right');
                app.CartEdit(k) = uieditfield(xyz, 'numeric', 'ValueDisplayFormat', '%.1f', 'Value', 0);
            end
            ap = uigridlayout(gl, [1 3], 'ColumnWidth', {175, 70, '1x'}, 'Padding', [0 0 0 0]);
            ap.Layout.Row = 3;
            app.PitchDrop = uidropdown(ap, 'Items', {'Automatic approach angle', 'Keep current angle', 'Fixed angle'}, ...
                'Value', 'Automatic approach angle', 'ValueChangedFcn', @(~, ~) app.onPitchMode());
            app.PitchEdit = uieditfield(ap, 'numeric', 'Limits', [-180 180], 'ValueDisplayFormat', '%.1f', 'Value', 45, 'Enable', 'off');
            uilabel(ap, 'Text', 'deg below horizontal', 'FontColor', [0.4 0.4 0.4]);
            bt = uigridlayout(gl, [1 2], 'Padding', [0 0 0 0]);
            bt.Layout.Row = 4;
            uibutton(bt, 'Text', 'Move to target', 'FontWeight', 'bold', 'BackgroundColor', [0.85 0.92 1], ...
                'ButtonPushedFcn', @(~, ~) app.onMove());
            uibutton(bt, 'Text', 'Use current position', 'ButtonPushedFcn', @(~, ~) app.copyCurrent());
            jl = uilabel(gl, 'Text', 'Jog the gripper (keeps the current approach angle):', 'FontWeight', 'bold');
            jl.Layout.Row = 5;
            jg = uigridlayout(gl, [2 4], 'ColumnWidth', {'1x', '1x', '1x', 90}, 'RowHeight', {28, 28}, 'Padding', [0 0 0 0], 'RowSpacing', 4);
            jg.Layout.Row = 6;
            axn = 'XYZ';
            for k = 1:3
                b = uibutton(jg, 'Text', ['+' axn(k)], 'ButtonPushedFcn', @(~, ~) app.onJog(k, +1)); b.Layout.Row = 1; b.Layout.Column = k;
                b = uibutton(jg, 'Text', ['-' axn(k)], 'ButtonPushedFcn', @(~, ~) app.onJog(k, -1)); b.Layout.Row = 2; b.Layout.Column = k;
            end
            sl = uilabel(jg, 'Text', 'Step (mm)'); sl.Layout.Row = 1; sl.Layout.Column = 4;
            app.StepDrop = uidropdown(jg, 'Items', {'1', '2', '5', '10', '20', '50'}, 'Value', '10');
            app.StepDrop.Layout.Row = 2; app.StepDrop.Layout.Column = 4;
            app.CartMsg = uitextarea(gl, 'Editable', 'off', 'Value', {'Enter a target and press "Move to target".'}, ...
                'FontSize', 12, 'BackgroundColor', [0.98 0.98 0.98]);
            app.CartMsg.Layout.Row = 7;
            hl = uilabel(gl, 'WordWrap', 'on', 'FontColor', [0.4 0.4 0.4], 'FontSize', 11, 'Text', ...
                ['The approach angle is the angle of the gripper axis below horizontal (90 = pointing straight down). ' ...
                 'Joints 1-4 position the gripper; the wrist roll and the gripper opening are kept.']);
            hl.Layout.Row = 8;
        end

        function buildInfoTab(app, tab)
            gl = uigridlayout(tab, [1 1], 'Padding', [6 6 6 6]);
            m = app.Model; K = app.Kin;
            lines = {
                'SO-101 DIGITAL TWIN - KINEMATIC MODEL'
                ''
                'Base frame: origin on the shoulder-pan axis at table level (bottom of the base).'
                'Z up, X forward (official SO-101 base X axis), Y to the left.  Units: mm, degrees.'
                ''
                'Joint                axis (in its frame)   min       max'};
            for j = 1:5
                lines{end+1} = sprintf('J%d %-16s  Z (revolute)        %7.1f   %7.1f deg', j, m.joint(j).name, rad2deg(m.joint(j).lim)); %#ok<AGROW>
            end
            lines{end+1} = sprintf('J6 gripper            prismatic (2 fingers) %5.1f   %7.1f mm opening', m.gripper.lim);
            lines = [lines; {''
                'Link lengths between joint axes (arm plane):'
                sprintf('  pan axis -> shoulder lift:  %.1f mm forward, %.1f mm above the table', real(K.c2), imag(K.c2))
                sprintf('  upper arm  (J2 -> J3):      %.2f mm', K.L(1))
                sprintf('  forearm    (J3 -> J4):      %.2f mm', K.L(2))
                sprintf('  wrist+tool (J4 -> TCP):     %.2f mm', K.L(3))
                sprintf('  sideways offset of the arm plane: %.2f mm', K.delta)
                ''
                'Sources:'
                '  Joints 1-4: official SO-101 URDF (TheRobotStudio/SO-ARM100, so101_new_calib).'
                '  Verified against your CAD: the official motor placement puts the servo screw'
                sprintf('  holes on your upper-arm holes (%d holes, best %.2f mm) and forearm holes (%d holes, best %.2f mm).', ...
                    m.report.regUpperArm.matchedHoles, m.report.regUpperArm.residuals(1), m.report.regLowerArm.matchedHoles, m.report.regLowerArm.residuals(1))
                '  Wrist (SO-100 part), wrist roll axis, gripper, TCP and all 3-D parts: your CAD.'
                ''
                'Simulation type: KINEMATIC (positions only). No masses, torques, gravity,'
                'servo dynamics or contact forces are simulated.'
                ''
                m.info}];
            ta = uitextarea(gl, 'Editable', 'off', 'Value', lines, 'FontName', 'Consolas', 'FontSize', 11);
            ta.Layout.Row = 1;
        end

        function buildReadout(app, parent)
            p = uipanel(parent, 'Title', 'Gripper (TCP) relative to the base frame', 'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            p.Layout.Row = 2;
            gl = uigridlayout(p, [7 4], 'RowHeight', [repmat({21}, 1, 6), {26}], 'ColumnWidth', {112, '1x', 128, '1x'}, ...
                'Padding', [8 2 8 2], 'RowSpacing', 2, 'BackgroundColor', [1 1 1]);
            names = {'X', 'Y', 'Z', 'Distance to base', 'Gripper opening', ...
                     'Yaw (heading)', 'Pitch (down +)', 'Roll (about axis)', 'Approach vector', 'Gripper servo (est.)'};
            keys = {'x', 'y', 'z', 'dist', 'grip', 'yaw', 'pitch', 'roll', 'appr', 'servo'};
            pos = [1 1; 2 1; 3 1; 4 1; 5 1; 1 3; 2 3; 3 3; 4 3; 5 3];
            for i = 1:numel(names)
                a = uilabel(gl, 'Text', names{i}, 'FontColor', [0.3 0.3 0.35]);
                a.Layout.Row = pos(i, 1); a.Layout.Column = pos(i, 2);
                v = uilabel(gl, 'Text', '-', 'FontWeight', 'bold', 'FontSize', 14, 'FontName', 'Consolas');
                v.Layout.Row = pos(i, 1); v.Layout.Column = pos(i, 2) + 1;
                app.Read.(keys{i}) = v;
            end
            app.Read.appr.FontSize = 10;
            app.CollisionLbl = uilabel(gl, 'Text', '', 'FontWeight', 'bold');
            app.CollisionLbl.Layout.Row = 6; app.CollisionLbl.Layout.Column = [1 4];
            n = uilabel(gl, 'FontSize', 10, 'FontColor', [0.45 0.45 0.45], 'WordWrap', 'on', 'Text', ...
                ['Distance = sqrt(X^2+Y^2+Z^2). Orientation of the gripper: yaw = heading of the approach axis, ' ...
                 'pitch = tilt below horizontal, roll = rotation about the approach axis (all 0 in the home pose).']);
            n.Layout.Row = 7; n.Layout.Column = [1 4];
        end

        % ========================================================= scene
        function buildScene(app)
            ax = app.Ax; m = app.Model;
            hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
            ax.DataAspectRatio = [1 1 1];
            ax.XLim = [-320 500]; ax.YLim = [-460 460]; ax.ZLim = [-5 540];
            ax.Projection = 'perspective';
            xlabel(ax, 'X (mm)'); ylabel(ax, 'Y (mm)'); zlabel(ax, 'Z (mm)');
            ax.Color = [0.99 0.99 1];
            app.TableObj = patch(ax, 'XData', [-320 500 500 -320], 'YData', [-460 -460 460 460], 'ZData', -0.3 * [1 1 1 1], ...
                'FaceColor', [0.86 0.84 0.79], 'FaceAlpha', 0.55, 'EdgeColor', [0.7 0.68 0.62], 'PickableParts', 'none');
            app.LinkTf = gobjects(1, numel(m.links));
            for i = 1:numel(m.links)
                app.LinkTf(i) = hgtransform(ax);
                for mm = m.links(i).mesh
                    % UserData = link index, so a mouse press knows which joint to move
                    patch('Parent', app.LinkTf(i), 'Vertices', double(mm.V), 'Faces', double(mm.F), 'FaceColor', mm.color, ...
                        'EdgeColor', 'none', 'FaceLighting', 'gouraud', 'BackFaceLighting', 'lit', ...
                        'AmbientStrength', 0.42, 'DiffuseStrength', 0.62, 'SpecularStrength', 0.25, 'SpecularExponent', 15, ...
                        'UserData', i, 'ButtonDownFcn', @(src, evt) app.onRobotDown(src, evt));
                end
            end
            names = {'Base', 'J1 pan', 'J2 lift', 'J3 elbow', 'J4 wrist', 'J5 roll'};
            len = [70 55 55 55 50 50];
            for i = 1:6, app.addTriad(app.LinkTf(i), len(i), names{i}); end
            app.TcpTf = hgtransform(ax);
            app.addTriad(app.TcpTf, 40, 'TCP');
            line(0, 0, 0, 'Parent', app.TcpTf, 'Marker', 'o', 'MarkerSize', 7, 'MarkerFaceColor', [1 0 1], 'Color', [1 0 1], ...
                'PickableParts', 'none');
            try
                light(ax, 'Position', [0.6 -0.8 1.2], 'Style', 'infinite');
                light(ax, 'Position', [-0.8 0.6 0.4], 'Style', 'infinite', 'Color', [0.45 0.45 0.5]);
            catch
            end
            app.setView('iso');
            app.applyMouseMode();
        end

        function addTriad(app, parent, L, label)
            col = [0.85 0.12 0.12; 0.10 0.62 0.15; 0.12 0.25 0.92];
            for k = 1:3
                e = zeros(1, 3); e(k) = L;
                h = line([0 e(1)], [0 e(2)], [0 e(3)], 'Parent', parent, 'Color', col(k, :), 'LineWidth', 2.5, ...
                    'PickableParts', 'none');
                app.FrameObjs(end+1) = h;
            end
            t = text(0, 0, L * 0.35, ['  ' label], 'Parent', parent, 'FontSize', 10, 'FontWeight', 'bold', ...
                'Color', [0.15 0.15 0.2], 'Interpreter', 'none', 'PickableParts', 'none');
            app.LabelObjs(end+1) = t;
        end

        function setView(app, name)
            ax = app.Ax;
            ax.XLim = [-320 500]; ax.YLim = [-460 460]; ax.ZLim = [-5 540];
            switch name
                case 'iso',   view(ax, [-38 22]);
                case 'front', view(ax, [90 0]);
                case 'side',  view(ax, [0 0]);
                case 'top',   view(ax, [0 90]);
            end
            ax.CameraTarget = [110 0 160];
            ax.CameraViewAngle = 8;
        end

        function applyVisibility(app)
            onoff = {'off', 'on'};
            set(app.FrameObjs, 'Visible', onoff{app.ChkFrames.Value + 1});
            set(app.LabelObjs, 'Visible', onoff{(app.ChkLabels.Value && app.ChkFrames.Value) + 1});
            app.TableObj.Visible = onoff{app.ChkTable.Value + 1};
        end

        function toggleWorkspace(app)
            if ~isempty(app.WorkspaceObj) && isvalid(app.WorkspaceObj)
                delete(app.WorkspaceObj); app.WorkspaceObj = []; return
            end
            n = 5000; lim = app.Kin.lim; P = zeros(n, 3); keep = false(n, 1);
            for i = 1:n
                q = [lim(:, 1)' + rand(1, 5) .* diff(lim, 1, 2)', app.Q(6)];
                [~, Tt] = so101_fk(app.Model, q);
                P(i, :) = Tt(1:3, 4)'; keep(i) = P(i, 3) >= 0;
            end
            P = P(keep, :);
            app.WorkspaceObj = scatter3(app.Ax, P(:, 1), P(:, 2), P(:, 3), 6, P(:, 3), 'filled', ...
                'MarkerFaceAlpha', 0.35, 'MarkerEdgeColor', 'none', 'PickableParts', 'none');
            colormap(app.Ax, turbo);
        end

        % ====================================================== behaviour
        function [lim, unit, ttl] = jointUiInfo(app, j)
            if j <= 5
                lim = rad2deg(app.Model.joint(j).lim); unit = 'deg';
                ttl = sprintf('J%d  %s', j, app.Model.joint(j).label);
            else
                lim = app.Model.gripper.lim; unit = 'mm';
                ttl = 'J6  Gripper (finger opening)';
            end
        end

        function q = clampQ(app, q)
            lim = [app.Kin.lim; app.Model.gripper.lim];
            q = min(max(q, lim(:, 1)'), lim(:, 2)');
        end

        function onJoint(app, j, val, src)
            app.StopAnim = true;
            q = app.Q;
            if j <= 5, q(j) = deg2rad(val); else, q(6) = val; end
            q = app.clampQ(q);
            if app.ChkBlock.Value
                c = so101_collision(app.Model, q);
                if c.any
                    what = {}; if c.table, what{end+1} = 'table'; end; if c.base, what{end+1} = 'base'; end
                    app.CollisionLbl.Text = sprintf('Blocked: %s would hit the %s', strjoin(c.links, ', '), strjoin(what, ' and '));
                    app.CollisionLbl.FontColor = [0.8 0.1 0.1];
                    if ~strcmp(src, 'slider'), app.syncControls(); end   % put the control back
                    return
                end
            end
            app.Q = q;
            app.refresh(false);
            % keep slider and number box in step (but never fight the slider being dragged)
            if j <= 5, v = rad2deg(q(j)); else, v = q(6); end
            app.setCtrl(j, v, strcmp(src, 'edit') || strcmp(src, 'sliderEnd'), ~strcmp(src, 'edit'));
        end

        function syncControls(app)
            for j = 1:6
                if j <= 5, v = rad2deg(app.Q(j)); else, v = app.Q(6); end
                app.setCtrl(j, v, true, true);
            end
        end

        function setCtrl(app, j, v, doSlider, doEdit)
            % write a joint value into its slider / number box, clamped to the control limits
            L = app.JSlider(j).Limits; v = min(max(v, L(1)), L(2));
            if doSlider, app.JSlider(j).Value = v; end
            if doEdit, app.JEdit(j).Value = v; end
        end

        function refresh(app, syncCtrl)
            [T, Tt] = so101_fk(app.Model, app.Q);
            for i = 1:numel(app.LinkTf), app.LinkTf(i).Matrix = T{i}; end
            app.TcpTf.Matrix = Tt;
            % while the mouse is dragging, update the numbers ~25 times per second
            if isempty(app.Drag) || toc(app.LastUI) > 0.04
                app.updateReadout(T, Tt);
                if syncCtrl, app.syncControls(); end
                app.LastUI = tic;
            end
            drawnow limitrate
        end

        function updateReadout(app, T, Tt)
            p = Tt(1:3, 4);
            f = @(v, u) sprintf('%8.1f %s', v, u);
            app.Read.x.Text = f(p(1), 'mm'); app.Read.y.Text = f(p(2), 'mm'); app.Read.z.Text = f(p(3), 'mm');
            app.Read.dist.Text = f(norm(p), 'mm');
            app.Read.grip.Text = f(app.Q(6), 'mm');
            e = rad2deg(gripperYPR(Tt(1:3, 1:3)));
            app.Read.yaw.Text = f(e(1), 'deg'); app.Read.pitch.Text = f(e(2), 'deg'); app.Read.roll.Text = f(e(3), 'deg');
            a = Tt(1:3, 3);
            app.Read.appr.Text = sprintf('%.2f, %.2f, %.2f', a);
            if app.Model.gripper.pinionRadius > 0
                app.Read.servo.Text = f(rad2deg(app.Q(6) / 2 / app.Model.gripper.pinionRadius), 'deg');
            else
                app.Read.servo.Text = '   n/a';
            end
            for j = 1:6
                [lim, unit] = app.jointUiInfo(j);
                if j <= 5, v = rad2deg(app.Q(j)); else, v = app.Q(6); end
                app.JInfo(j).Text = sprintf('Current: %.1f %s     Min: %.1f %s     Max: %.1f %s', v, unit, lim(1), unit, lim(2), unit);
            end
            c = so101_collision(app.Model, app.Q, T);
            if c.any
                what = {}; if c.table, what{end+1} = 'table'; end; if c.base, what{end+1} = 'base'; end
                app.CollisionLbl.Text = sprintf('COLLISION: %s with the %s', strjoin(c.links, ', '), strjoin(what, ' and '));
                app.CollisionLbl.FontColor = [0.8 0.1 0.1];
            else
                app.CollisionLbl.Text = 'No collision with the table or the base';
                app.CollisionLbl.FontColor = [0.1 0.55 0.2];
            end
        end

        % ------------------------------------------------------- Cartesian
        function onPitchMode(app)
            if strcmp(app.PitchDrop.Value, 'Fixed angle'), app.PitchEdit.Enable = 'on'; else, app.PitchEdit.Enable = 'off'; end
        end

        function copyCurrent(app)
            [~, Tt] = so101_fk(app.Model, app.Q);
            for k = 1:3, app.CartEdit(k).Value = round(Tt(k, 4), 1); end
            app.PitchEdit.Value = round(rad2deg(so101_pitch(app.Kin, app.Q)), 1);
        end

        function onMove(app)
            xyz = [app.CartEdit.Value];
            opts.q0 = app.Q; opts.collision = app.ChkBlock.Value;
            switch app.PitchDrop.Value
                case 'Automatic approach angle', opts.pitch = NaN;
                case 'Keep current angle',       opts.pitch = so101_pitch(app.Kin, app.Q);
                otherwise,                       opts.pitch = deg2rad(app.PitchEdit.Value);
            end
            [q, info] = so101_ik(app.Model, xyz, opts);
            app.showCartMessage(info.reachable, info.message, info, xyz);
            if info.reachable, app.animateTo(q, 0.9); end
        end

        function onJog(app, k, sgn)
            step = str2double(app.StepDrop.Value);
            [~, Tt] = so101_fk(app.Model, app.Q);
            xyz = Tt(1:3, 4)'; xyz(k) = xyz(k) + sgn * step;
            opts.q0 = app.Q; opts.collision = app.ChkBlock.Value;
            opts.pitch = so101_pitch(app.Kin, app.Q);
            [q, info] = so101_ik(app.Model, xyz, opts);
            if ~info.reachable
                msg1 = info.message;
                opts.pitch = NaN; [q, info] = so101_ik(app.Model, xyz, opts);
                if info.reachable, info.message = ['Could not keep the approach angle (' msg1 '), so it was changed. ' info.message]; end
            end
            app.showCartMessage(info.reachable, info.message, info, xyz);
            if info.reachable
                app.animateTo(q, 0.25);
                for kk = 1:3, app.CartEdit(kk).Value = round(xyz(kk), 1); end
            end
        end

        function showCartMessage(app, ok, msg, info, xyz)
            if nargin < 5, xyz = [NaN NaN NaN]; end
            if ok
                L = {sprintf('REACHABLE  target (%.1f, %.1f, %.1f) mm', xyz), msg, ...
                     sprintf('Approach angle %.1f deg below horizontal, position error %.1e mm', rad2deg(info.pitch), info.error)};
                app.CartMsg.FontColor = [0.05 0.45 0.15];
            else
                L = {sprintf('NOT REACHABLE  target (%.1f, %.1f, %.1f) mm', xyz), msg, 'The robot was not moved.'};
                app.CartMsg.FontColor = [0.75 0.1 0.1];
            end
            app.CartMsg.Value = L;
        end

        % ------------------------------------------------------- motion
        function animateTo(app, qt, duration)
            if nargin < 3, duration = 0.8; end
            qt = app.clampQ(qt);
            q0 = app.Q;
            path = q0 + (qt - q0) .* linspace(0, 1, 25)';
            if app.ChkBlock.Value && app.pathCollides(path)
                via = app.Model.home; via(5:6) = q0(5:6);
                p1 = q0 + (via - q0) .* linspace(0, 1, 25)'; p2 = via + (qt - via) .* linspace(0, 1, 25)';
                if ~app.pathCollides(p1) && ~app.pathCollides(p2)
                    app.runPath(q0, via, duration / 2); app.runPath(via, qt, duration / 2);
                    return
                end
                app.CartMsg.Value = [app.CartMsg.Value; {'The direct joint-space path would hit the table/base; moved without the check.'}];
            end
            app.runPath(q0, qt, duration);
        end

        function tf = pathCollides(app, path)
            tf = false;
            for i = 1:size(path, 1)
                if so101_collision(app.Model, path(i, :)).any, tf = true; return; end
            end
        end

        function runPath(app, q0, qt, duration)
            app.StopAnim = false; app.Busy = true;
            n = max(2, min(60, round(duration * 50)));
            t0 = tic;
            for k = 1:n
                if app.StopAnim || ~isvalid(app.Fig), break; end
                s = k / n; s = s * s * (3 - 2 * s);
                app.Q = q0 + (qt - q0) * s;
                app.refresh(true);
                dt = duration * k / n - toc(t0); if dt > 0, pause(dt); end
            end
            app.Busy = false;
        end

        function stopMotion(app), app.StopAnim = true; end

        function goHome(app)
            q = app.Model.home; q(6) = app.Q(6);
            app.animateTo(q, 1.0);
        end

        function randomPose(app)
            lim = app.Kin.lim;
            for tries = 1:200
                q = [lim(:, 1)' + rand(1, 5) .* diff(lim, 1, 2)', app.Q(6)];
                if ~so101_collision(app.Model, q).any, break; end
            end
            app.animateTo(q, 1.2);
        end

        function onClose(app)
            app.StopAnim = true;
            delete(app.Fig);
        end

        % ===================================================== mouse control
        function applyMouseMode(app)
            % On: pressing the robot moves it, pressing empty space turns the view
            % (handled below), the wheel zooms (built in).  Off: MATLAB's normal rotate/zoom.
            try
                if app.ChkMouse.Value
                    app.Ax.Interactions = zoomInteraction;
                else
                    app.Ax.Interactions = [rotateInteraction, zoomInteraction];
                end
                enableDefaultInteractivity(app.Ax);
            catch
                if app.ChkMouse.Value, disableDefaultInteractivity(app.Ax); else, enableDefaultInteractivity(app.Ax); end
            end
            app.Drag = []; app.HoverK = -1;
            app.setHint(app.defaultHint());
        end

        function s = defaultHint(app)
            if app.ChkMouse.Value
                s = ['Mouse: drag an arm part = turn its joint  |  drag the gripper = move it  ' ...
                     '(Shift = wrist roll, right button = open/close)  |  drag empty space = turn the view  |  wheel = zoom'];
            else
                s = 'Mouse: drag = turn the view, wheel = zoom.  Tick "Mouse moves robot" to move the arm with the mouse.';
            end
        end

        function setHint(app, s)
            if ~strcmp(app.HintLbl.Text, s), app.HintLbl.Text = s; end
        end

        function tf = isRobotPatch(~, h)
            tf = ~isempty(h) && isscalar(h) && isa(h, 'matlab.graphics.primitive.Patch') && ...
                 isnumeric(h.UserData) && isscalar(h.UserData) && h.UserData >= 1;
        end

        function tf = isInAxes(app, h)
            tf = false;
            while ~isempty(h) && isscalar(h) && isvalid(h)
                if isequal(h, app.Ax), tf = true; return; end
                if ~isprop(h, 'Parent'), return; end
                h = h.Parent;
            end
        end

        function onFigDown(app, evt)
            if ~app.ChkMouse.Value || ~isempty(app.Drag), return; end
            hit = [];
            try, hit = evt.HitObject; catch, end %#ok<NOCOM>
            if isempty(hit), try, hit = app.Fig.CurrentObject; catch, end, end %#ok<NOCOM>
            if app.isRobotPatch(hit), return; end      % the part's own ButtonDownFcn starts the drag
            if app.isInAxes(hit), app.startViewDrag(); end
        end

        function onRobotDown(app, src, evt)
            if ~app.ChkMouse.Value, return; end
            k = src.UserData;
            try
                cp = app.Ax.CurrentPoint; F0 = cp(1, :)'; B0 = cp(2, :)';
                d0 = (B0 - F0) / norm(B0 - F0);
                P0 = [];
                try, P0 = evt.IntersectionPoint(:); catch, end %#ok<NOCOM>
                if isempty(P0) || any(~isfinite(P0))
                    T = so101_fk(app.Model, app.Q); o = T{k}(1:3, 4);
                    P0 = F0 + ((o - F0)' * d0) * d0;      % point of the ray closest to the part
                end
                app.beginDrag(k, app.Fig.SelectionType, P0, d0);
            catch err
                app.Drag = [];
                app.setHint(['Mouse error: ' err.message]);
            end
        end

        function onFigMotion(app, evt)
            if isempty(app.Drag), app.hover(evt); return; end
            if app.InMotion, return; end
            app.InMotion = true;
            try
                if strcmp(app.Drag.mode, 'view')
                    p = app.Fig.CurrentPoint; dp = p - app.Drag.px;
                    app.Drag.px = p;
                    camorbit(app.Ax, -0.4 * dp(1), -0.4 * dp(2), 'data', [0 0 1]);
                    drawnow limitrate
                else
                    cp = app.Ax.CurrentPoint;
                    app.dragStep(cp(1, :)', cp(2, :)');
                end
            catch err
                app.setHint(['Mouse error: ' err.message]);
            end
            app.InMotion = false;
        end

        function onFigUp(app)
            app.endDrag();
        end

        function hover(app, evt)
            if ~app.ChkMouse.Value, return; end
            hit = [];
            try, hit = evt.HitObject; catch, end %#ok<NOCOM>
            k = 0; if app.isRobotPatch(hit), k = hit.UserData; end
            if k == app.HoverK, return; end
            app.HoverK = k;
            try
                if k >= 2, app.Fig.Pointer = 'hand'; else, app.Fig.Pointer = 'arrow'; end
            catch
            end
            if k >= 2 && k <= 5
                app.setHint(sprintf('J%d %s: press and drag to turn this joint', k - 1, app.Model.joint(k - 1).label));
            elseif k >= 6
                app.setHint('Gripper: drag = move it in space (IK)  |  Shift + drag = wrist roll  |  right-button drag = open / close');
            elseif k == 1
                app.setHint('Base: fixed to the table (drag it to turn the view)');
            else
                app.setHint(app.defaultHint());
            end
        end

        function startViewDrag(app)
            app.Drag = struct('mode', 'view', 'px', app.Fig.CurrentPoint);
        end

        function startJointDrag(app, j, P0, d0)
            T = so101_fk(app.Model, app.Q);
            Fj = T{j + 1}; o = Fj(1:3, 4); a = Fj(1:3, 3);      % joint j: origin and axis (base frame)
            r0 = P0 - o; r0p = r0 - (r0' * a) * a;
            if norm(r0p) < 8                                   % pressed on the axis: lever to the next joint
                [~, Tt] = so101_fk(app.Model, app.Q);
                if j < 5, nxt = T{j + 2}(1:3, 4); else, nxt = Tt(1:3, 4); end
                r0 = nxt - o; r0p = r0 - (r0' * a) * a;
                if norm(r0p) < 8
                    w = cross(a, d0); if norm(w) < 0.1, w = cross(a, [1; 0; 0]); end
                    r0p = 60 * w / norm(w);
                end
                P0 = o + r0p;
            end
            app.Drag = struct('mode', 'joint', 'j', j, 'o', o, 'a', a, 'P0', P0, 'r0p', r0p, ...
                'q0', app.Q(j), 'last', 0, 'usePlane', abs(d0' * a) > 0.3, 'n', d0);
        end

        function startTcpDrag(app, P0, d0)
            [~, Tt] = so101_fk(app.Model, app.Q);
            app.Drag = struct('mode', 'tcp', 'P0', P0, 'n', d0, 'off', P0 - Tt(1:3, 4), ...
                'pitch', so101_pitch(app.Kin, app.Q));
        end

        function startGripDrag(app, P0, d0)
            T = so101_fk(app.Model, app.Q); G = T{6};
            y = G(1:3, 2); side = sign((P0 - G(1:3, 4))' * y); if side == 0, side = 1; end
            app.Drag = struct('mode', 'grip', 'P0', P0, 'n', d0, 'y', y, 'side', side, 'g0', app.Q(6));
        end

        function X = rayOnPlane(~, F, B, P0, n)
            % intersection of the mouse ray F->B with the plane through P0 with normal n
            d = B - F; den = d' * n;
            if abs(den) < 1e-9, X = []; return; end
            X = F + ((P0 - F)' * n / den) * d;
        end

        function dragJoint(app, F, B)
            D = app.Drag;
            if D.usePlane          % follow the mouse around the joint axis
                X = app.rayOnPlane(F, B, D.P0, D.a); if isempty(X), return; end
                v = X - D.o; vp = v - (v' * D.a) * D.a;
                if norm(vp) < 1e-6, return; end
                ang = atan2(D.a' * cross(D.r0p, vp), D.r0p' * vp);
                ang = D.last + mod(ang - D.last + pi, 2 * pi) - pi;     % continuous past +-180 deg
            else                   % joint plane seen edge-on: use the mouse motion along the tangent
                X = app.rayOnPlane(F, B, D.P0, D.n); if isempty(X), return; end
                tg = cross(D.a, D.r0p); tg = tg / norm(tg);
                ang = ((X - D.P0)' * tg) / norm(D.r0p);
            end
            app.Drag.last = ang;
            q = app.Q; q(D.j) = D.q0 + ang;
            app.applyDragQ(q, D.j);
        end

        function dragTcp(app, F, B)
            D = app.Drag;
            X = app.rayOnPlane(F, B, D.P0, D.n); if isempty(X), return; end
            target = X - D.off;
            opts = struct('q0', app.Q, 'pitch', D.pitch, 'collision', app.ChkBlock.Value);
            [q, info] = so101_ik(app.Model, target', opts);
            if ~info.reachable                       % keep following the mouse, even if the angle must change
                opts.pitch = NaN; [q2, info2] = so101_ik(app.Model, target', opts);
                if info2.reachable, q = q2; info = info2; end
            end
            if info.reachable
                app.Q = q; app.refresh(true);
                for k = 1:3, app.CartEdit(k).Value = round(target(k), 1); end
                app.setHint(sprintf('Gripper TCP:  X %.1f   Y %.1f   Z %.1f mm   (distance %.1f mm)', target, norm(target)));
            else
                app.setHint(['Cannot go there: ' info.message]);
            end
        end

        function dragGrip(app, F, B)
            D = app.Drag;
            X = app.rayOnPlane(F, B, D.P0, D.n); if isempty(X), return; end
            q = app.Q; q(6) = D.g0 + 2 * D.side * ((X - D.P0)' * D.y);
            app.applyDragQ(q, 6);
        end

        function applyDragQ(app, q, j)
            qc = app.clampQ(q);
            atLimit = abs(qc(j) - q(j)) > 1e-9;
            if app.ChkBlock.Value
                c = so101_collision(app.Model, qc);
                if c.any
                    what = {}; if c.table, what{end+1} = 'table'; end; if c.base, what{end+1} = 'base'; end
                    app.setHint(sprintf('Blocked: %s would hit the %s', strjoin(c.links, ', '), strjoin(what, ' and ')));
                    return
                end
            end
            app.Q = qc; app.refresh(true);
            [~, unit, ttl] = app.jointUiInfo(j);
            if j <= 5, v = rad2deg(qc(j)); else, v = qc(6); end
            s = sprintf('%s = %.1f %s', ttl, v, unit);
            if atLimit, s = [s '   (joint limit reached)']; end
            app.setHint(s);
        end
    end
end

function e = gripperYPR(Rt)
% Gripper orientation as [yaw pitch roll] (rad) of the "pointing frame"
% F = [approach, opening, approach x opening] = [z_t, y_t, -x_t], with
% F = Rz(yaw) * Ry(pitch) * Rx(roll).  In the home pose F = identity, so all
% three angles are 0; pitch > 0 means the gripper points downwards.
F = [Rt(:, 3), Rt(:, 2), -Rt(:, 1)];
cp = hypot(F(3, 2), F(3, 3));
if cp > 1e-6
    e = [atan2(F(2, 1), F(1, 1)), atan2(-F(3, 1), cp), atan2(F(3, 2), F(3, 3))];
else
    % gripper pointing straight down/up: yaw and roll are not separable -> roll := 0,
    % yaw = direction of the finger-opening axis
    e = [atan2(-F(1, 2), F(2, 2)), atan2(-F(3, 1), cp), 0];
end
end
