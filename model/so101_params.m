function P = so101_params()
%SO101_PARAMS  Fixed parameters of the SO-101 digital twin and where each one comes from.
%
%   Units everywhere: millimetres and radians.
%
%   Sources
%   [URDF]  Official SO-101 robot description, TheRobotStudio/SO-ARM100,
%           Simulation/SO101/so101_new_calib.urdf (Apache-2.0). Values converted m -> mm.
%           Angles written there as 3.14159 / 1.5708 are exact pi / pi/2 and are used as such.
%   [CAD]   Your assembly arm_modified.STEP (SolidWorks 2026 export, units cm).
%           Used for: base, SO-100 wrist, custom MG90S gripper, all 3-D geometry.
%
%   Why both: the CAD contains official SO-101 parts for the shoulder, upper arm and
%   forearm, but three servos in the CAD assembly are swung out of their seats
%   (each was pinned by one screw only).  Placing the motors exactly where the
%   official URDF puts them makes their screw holes coincide with the holes of
%   your CAD parts (residual 0.04 - 0.09 mm), so the official joint geometry is
%   used for joints 1-4 and the CAD geometry for the parts the URDF does not
%   describe (your SO-100 wrist and custom gripper).

root = fileparts(fileparts(mfilename('fullpath')));
P.root = root;
P.stepFile = fullfile(fileparts(root), 'arm_modified.STEP');   % next to the project folder
P.cadCache = fullfile(root, 'data', 'arm_modified_cad.mat');
P.modelFile = fullfile(root, 'data', 'so101_model.mat');
P.chordTol = 0.1;                                             % mesh chord tolerance (mm)

rpy = @(v) rotz(v(3)) * roty(v(2)) * rotx(v(1));               % URDF fixed-axis XYZ
P.rpy = rpy;

% ---- [URDF] joint origins: parent link frame -> joint frame at q = 0 ------
J = struct('name', {}, 'xyz', {}, 'rpy', {}, 'lim', {});
J(1) = struct('name', 'shoulder_pan',  'xyz', [ 38.8353  -8.97657e-06   62.4], 'rpy', [ pi     0      -pi  ], 'lim', [-1.91986 1.91986]);
J(2) = struct('name', 'shoulder_lift', 'xyz', [-30.3992 -18.2778     -54.2], 'rpy', [-pi/2 -pi/2     0  ], 'lim', [-1.74533 1.74533]);
J(3) = struct('name', 'elbow_flex',    'xyz', [-112.57  -28.0          0  ], 'rpy', [ 0     0       pi/2], 'lim', [-1.69    1.69   ]);
J(4) = struct('name', 'wrist_flex',    'xyz', [-134.9     5.2          0  ], 'rpy', [ 0     0      -pi/2], 'lim', [-1.65806 1.65806]);
J(5) = struct('name', 'wrist_roll',    'xyz', [NaN NaN NaN],                'rpy', [NaN NaN NaN],       'lim', [-2.74385 2.84121]);  % origin from [CAD]
P.urdfJoint = J;

% ---- [URDF] STS3215 motor placements (mesh origins) in their holder link frames
%      motor 1 in base_link, motor 2 in shoulder, motor 3 in upper arm, motor 4 in lower arm
P.urdfMotor = struct('xyz', {[26.3353 -8.97657e-06 43.7], [-30.3992 0.422241 -41.7], [-112.57 -15.5 18.7], [-122.4 5.2 18.7]}, ...
                     'rpy', {[0 0 0],                     [pi/2 pi/2 0],            [-pi 0 -pi/2],       [-pi 0 -pi]});
% In the official motor model the output shaft is at (12.5, 0, z) and the joint
% origin at z = 18.7 (verified: holds for all four joints of the URDF).
P.motorShaftXY = [12.5 0];
P.motorJointZ = 18.7;

% ---- Joint limits ---------------------------------------------------------
% Joints 1-5: [URDF] limits (degrees: +-110, +-100, +-96.8, +-95, -157.2/+162.8).
% Gripper: opening range measured on the CAD finger/rail geometry (set by the builder).
P.jointNames = {'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'};
P.jointLabels = {'Shoulder pan', 'Shoulder lift', 'Elbow flex', 'Wrist flex', 'Wrist roll', 'Gripper'};

% ---- CAD component names ----------------------------------------------------
asm = char([1057 1073 1086 1088 1082 1072 49 52]);   % "Сборка14" (servo sub-assembly in the CAD)
P.cad.servoGroups = {asm, [asm '_1'], [asm '_2'], [asm '_3'], [asm '_4']};   % servo 1..5
P.cad.servoOutput = {'GE_27', char([37329 23646])};                            % output gear, metal horns ("金属...")
P.cad.servoHousing = {'ZK_122', 'SG-ZIJI_15', 'XG-ZIJI_16'};
P.cad.base = {'Base_SO101 v13', 'Base_08p', 'disco120', 'PCB', 'WaveShare_Mounting_Plate_SO101', ...
              'CRFHTSTATI ANSI B18.6.4 - 1-42 x 3_16 Steel Grade 2 Plain', '50375033wbm000_01'};
P.cad.shoulder = {'Rotation_Pitch_SO101'};
P.cad.upperArm = {'Upper_arm_SO101'};
P.cad.lowerArm = {'Under_arm_SO101'};
P.cad.wrist = {'Wrist_Roll_Pitch_SO100'};
P.cad.gripper = {'gripper'};
P.cad.finger = 'gripper_finger';
P.cad.fingerPad = 'dito1';
P.cad.pinion = {'gripper_spur_gear v2', 'MG90S 9g Micro Servo Medium Horn 12 holes', 'BS 4168 - M2,5 x 10'};
P.cad.gripperServoHorn = 'MG90S 9g Micro Servo Medium Horn 12 holes';
% parts fully hidden inside a servo housing (or decorative lettering): not drawn
P.cad.hiddenParts = {'GE_27', 'MOTOR-1723_3', 'PCB-CHAZUO_92', 'scritta_MG90s'};

% ---- Colours ------------------------------------------------------------------
P.color.printed  = [0.93 0.93 0.95];
P.color.base     = [0.30 0.33 0.38];
P.color.servo    = [0.12 0.12 0.14];
P.color.metal    = [0.72 0.72 0.75];
P.color.pcb      = [0.10 0.45 0.25];
P.color.gripper  = [0.98 0.62 0.15];
P.color.wrist    = [0.35 0.60 0.95];
end

function R = rotx(a), R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)]; end
function R = roty(a), R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)]; end
function R = rotz(a), R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1]; end
