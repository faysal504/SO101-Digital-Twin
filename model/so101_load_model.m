function model = so101_load_model(rebuild)
%SO101_LOAD_MODEL  Load the digital-twin model (builds it from the STEP file the first time).
%   model = so101_load_model()        load data/so101_model.mat, build if missing
%   model = so101_load_model(true)    rebuild from the cached CAD import
if nargin < 1, rebuild = false; end
P = so101_params();
if rebuild || ~isfile(P.modelFile)
    model = so101_build_model();
else
    S = load(P.modelFile, 'model'); model = S.model;
end
end
