function app = run_so101()
%RUN_SO101  Start the SO-101 digital twin (run this file in MATLAB).
%
%   The first run builds the model from arm_modified.STEP (about 1 minute).
%   After that it opens in a few seconds.
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'model'), fullfile(root, 'cad_import'), fullfile(root, 'app'), fullfile(root, 'tests'));
model = so101_load_model();
app = SO101DigitalTwin(model);
if nargout == 0, clear app; end
end
