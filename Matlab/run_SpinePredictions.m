% Initial testing for OpenSim predictive simulation of spinal deformity
% fixation
% OpenSim Advanced Users Workshop - Stanford, March 2025
% Pavlos Silvestros, PhD - University of California, San Francisco

clear;
clear java;
close all
clc;
%% Set-up

% Import OpenSim libraries
import org.opensim.modeling.*

% Flags for model options
flag_StengthenModel = true;
flag_Syngergy       = false;

% Artificial weighting to group spine muscles (simplify opt. problem)
weights_r           = [1, 1, 1, 1, 1, 1, 1, 1];
weights_l           = [1, 1, 1, 1, 1, 1, 1, 1];

% Flags for weld joints (simple model of IVJ fusion)
flag_weldL1L2       = true;
flag_weldL2L3       = true;
flag_weldL3L4       = false;
flag_weldL4L5       = false;
flag_weldL5S1       = false;

% Allignments of fused joints to approximate "new spinal orientation" (only F/E at the moment)
% active only if weld flags are active
weldL1L2_offset     = -10;
weldL2L3_offset     = -10;
weldL3L4_offset     = 0;
weldL4L5_offset     = 0;
weldL5S1_offset     = 0;

%% Load Model and Data
model_files = {'Lumbar_minus_psoas_iliocostalisL.osim', 'Lumbar_C_210_illioAll.osim'};

model_file = ['../OpenSim/In/Models/' model_files{2}];

osim_model = Model(model_file);
init_state = osim_model.initSystem();

%% Muscles
% Replace muscles with DeGrootFregly for Moco
DeGrooteFregly2016Muscle.replaceMuscles(osim_model);

% Make problems easier to solve by strengthening the Model and widening the active force-length curve.
for i_m = 0:osim_model.getMuscles().getSize()-1
    musc = osim_model.updMuscles().get(i_m);
    musc.setMinControl(0);
    musc.set_ignore_activation_dynamics(false);
    musc.set_ignore_tendon_compliance(false);

    if flag_StengthenModel == true
   
        % Strengthens Model
        % Abdominals
        if strcmp(string(musc.getName()), 'rect_abd_r') || strcmp(string(musc.getName()), 'rect_abd_l') 
            musc.set_max_isometric_force(1 * musc.get_max_isometric_force());
        % Large moment arms
        elseif strcmp(string(musc.getName()), 'IL_R5_l') || strcmp(string(musc.getName()), 'IL_R5_r') || strcmp(string(musc.getName()), 'IL_R6_l') || strcmp(string(musc.getName()), 'IL_R6_r') 
            musc.set_max_isometric_force(450); % These are arbitrary values used to set this framework up. Correct ones need to be identified
        else
            musc.set_max_isometric_force(5 * musc.get_max_isometric_force()); % These are arbitrary values used to set this framework up. Correct ones need to be identified
        end
        
        dgf = DeGrooteFregly2016Muscle.safeDownCast(musc);
        % Widens Muscle F-L curve
        dgf.set_active_force_width_scale(1.5);
        dgf.set_tendon_compliance_dynamics_mode('implicit');
    end

end

if flag_Syngergy == true

    ilioC_l = {
        % 'IL_L1_l', 'IL_L2_l', 'IL_L3_l', 'IL_L4_l', ...
        'IL_R5_l', 'IL_R6_l', 'IL_R7_l', 'IL_R8_l', 'IL_R9_l', 'IL_R10_l', 'IL_R11_l', 'IL_R12_l'...
        };

    ilioC_r = {
         % 'IL_L1_r', 'IL_L2_r', 'IL_L3_r', 'IL_L4_r',... 
        'IL_R5_r', 'IL_R6_r','IL_R7_r', 'IL_R8_r', 'IL_R9_r', 'IL_R10_r', 'IL_R11_r', 'IL_R12_r'...
        };
    
    %% Synergy Controller - LEFT
    synergy_contr_l = SynergyController();
    synergy_contr_l.setName('leftSyn');

    % TO DO: Add controller input (.synergy_vectors())?

    for i_mus = 1:numel(ilioC_l)
        synergy_contr_l.addActuator(Muscle.safeDownCast(osim_model.getMuscles().get(ilioC_l{i_mus})));
    end

    synergy_vect_l = SynergyVector();

    % Initialize weight vector
    
    synergy_w_l = Vector(length(weights_l),1); % how-to:  Vector(size,value)
    
    for i_l = 1:length(weights_l)
        synergy_w_l.set(i_l - 1,weights_l(i_l));
    end

    synergy_contr_l.addSynergyVector(synergy_w_l);

     %% Synergy Controller - RIGHT
    synergy_contr_r = SynergyController();
    synergy_contr_r.setName('rightSyn')
    % TO DO: Add controller input (.synergy_vectors())?

    for i_mus = 1:numel(ilioC_r)
        synergy_contr_r.addActuator(Muscle.safeDownCast(osim_model.getMuscles().get(ilioC_r{i_mus})));
    end
    
    synergy_vect_r = SynergyVector();

    % Initialize weight vector
    synergy_w_r = Vector(length(weights_r),1); % how-to:  Vector(size,value)
    
    for i_r = 1:length(weights_r)
        synergy_w_r.set(i_r - 1,weights_r(i_l));
    end

    synergy_contr_r.addSynergyVector(synergy_w_r);
    
end
%% Joints

% Increase Independent coordinate range (L5-S1 joint; flex_extension) to allow for more
% extension after fusion in flexion (NOTE: should do similar for fusion in
% extension)
osim_model.updJointSet.get('L5_S1_IVDjnt').get_coordinates(0).set_range(0,-2);
osim_model.updJointSet.get('L5_S1_IVDjnt').get_coordinates(0).set_range(1,0.9);

% Create "spine fusion"
if flag_weldL1L2 == true

    cL1L2_FE = osim_model.getConstraintSet().get('L1_L2_FE_con');
    cL1L2_AR = osim_model.getConstraintSet().get('L1_L2_AR_con');
    cL1L2_LB = osim_model.getConstraintSet().get('L1_L2_LB_con');
    
    osim_model.updConstraintSet().remove(cL1L2_FE);
    osim_model.updConstraintSet().remove(cL1L2_AR);
    osim_model.updConstraintSet().remove(cL1L2_LB);

    osim_model.getJointSet.get('L1_L2_IVDjnt').get_frames(1).set_orientation(Vec3(0,0,deg2rad(weldL1L2_offset)));

    ModelFactory.replaceJointWithWeldJoint(osim_model,'L1_L2_IVDjnt');
end

if flag_weldL2L3 == true

    cL2L3_FE = osim_model.getConstraintSet().get('L2_L3_FE_con');
    cL2L3_AR = osim_model.getConstraintSet().get('L2_L3_AR_con');
    cL2L3_LB = osim_model.getConstraintSet().get('L2_L3_LB_con');
    
    osim_model.updConstraintSet().remove(cL2L3_FE);
    osim_model.updConstraintSet().remove(cL2L3_AR);
    osim_model.updConstraintSet().remove(cL2L3_LB);

    osim_model.getJointSet.get('L2_L3_IVDjnt').get_frames(1).set_orientation(Vec3(0,0,deg2rad(weldL2L3_offset)));


    ModelFactory.replaceJointWithWeldJoint(osim_model,'L2_L3_IVDjnt');
end

if flag_weldL3L4 == true
    
    cL3L4_FE = osim_model.getConstraintSet().get('L3_L4_FE_con');
    cL3L4_AR = osim_model.getConstraintSet().get('L3_L4_AR_con');
    cL3L4_LB = osim_model.getConstraintSet().get('L3_L4_LB_con');
    
    osim_model.updConstraintSet().remove(cL3L4_FE);
    osim_model.updConstraintSet().remove(cL3L4_AR);
    osim_model.updConstraintSet().remove(cL3L4_LB);
    
    ModelFactory.replaceJointWithWeldJoint(osim_model,'L3_L4_IVDjnt');
end

if flag_weldL4L5 == true
    
    cL4L5_FE = osim_model.getConstraintSet().get('L4_L5_FE_con');
    cL4L5_AR = osim_model.getConstraintSet().get('L4_L5_AR_con');
    cL4L5_LB = osim_model.getConstraintSet().get('L4_L5_LB_con');
    
    osim_model.updConstraintSet().remove(cL4L5_FE);
    osim_model.updConstraintSet().remove(cL4L5_AR);
    osim_model.updConstraintSet().remove(cL4L5_LB);

    ModelFactory.replaceJointWithWeldJoint(osim_model,'L4_L5_IVDjnt');
end

if flag_weldL5S1 == true
    cL5S1_FE = osim_model.getConstraintSet().get('L5_S1_FE_con');
    cL5S1_AR = osim_model.getConstraintSet().get('L5_S1_AR_con');
    cL5S1_LB = osim_model.getConstraintSet().get('L5_S1_LB_con');
    
    osim_model.updConstraintSet().remove(cL5S1_FE);
    osim_model.updConstraintSet().remove(cL5S1_AR);
    osim_model.updConstraintSet().remove(cL5S1_LB);
    ModelFactory.replaceJointWithWeldJoint(osim_model,'L5_S1_IVDjnt');

end

%% Finalise model set-up and print

osim_model.finalizeConnections();
osim_model.initSystem();
time_stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
new_model_gui = '../OpenSim/In/Models/GUI_' + time_stamp + '_lumbar_check.osim';

osim_model.setName(time_stamp)
osim_model.print(new_model_gui);

% Add SynergyController Print model without controller for GUI (API uses a
% more recent OpenSim version for the Synergy that isn't supported by the
% latest GUI version OS 4.5)
if flag_Syngergy == true
    osim_model.addController(synergy_contr_l);
    osim_model.finalizeConnections();
    osim_model.initSystem();

    osim_model.addController(synergy_contr_r);
    osim_model.finalizeConnections();
    osim_model.initSystem();

    new_model = '../OpenSim/In/Models/' + time_stamp + '_lumbar_check.osim';
    osim_model.setName(time_stamp)
    osim_model.print(new_model);
else
    new_model = new_model_gui;
end

%% Moco Setup

% Moco
study=MocoStudy();

% Initialise and Access optimisation Problem
problem=study.updProblem();

% Pass Model (system dynamics) to Problem
problem.setModel(osim_model);

%% Bounds and constraints

% Set time bounds
problem.setTimeBounds(MocoInitialBounds(0),MocoFinalBounds(0.01, 10));

% Task Bounds

% Set q Initial
problem.setStateInfo('/jointset/L5_S1_IVDjnt/flex_extension/value', [],-1.710, []); % init: free = -0.639, L1L2/L2L3 (0,0) = -1.116 , L1L2/L2L3 (0,0) = -0.575
problem.setStateInfo('/jointset/L5_S1_IVDjnt/lat_bending/value', [-0.05, 0.05],0,[]);
problem.setStateInfo('/jointset/L5_S1_IVDjnt/axial_rotation/value', [-0.05, 0.05],0,[]);

% Set q_dot Initial and Final
problem.setStateInfoPattern('/jointset/.*/speed', [-50,50],0,0);


% Set muscle activation bounds
problem.setStateInfoPattern('/forceset/.*/activation', [0.05,1],0.05,[]);

%% Goals (Cost Function)

% Minimise Time
problem.addGoal(MocoFinalTimeGoal('time',1));

% End Point cost
end_point_cost_01 = MocoMarkerFinalGoal('torso_cost', 1000);
cent_Sternum = osim_model.getMarkerSet.get('torso_marker').get_location();
cent_Sternum_target = osim_model.getMarkerSet.get('torso_target_up').get_location();

end_point_cost_01.setPointName('/markerset/torso_marker')
end_point_cost_01.setReferenceLocation(cent_Sternum_target);
problem.addGoal(end_point_cost_01);

% Minimise Effort
% control_cost = MocoControlGoal('effort');
problem.addGoal(MocoControlGoal('effort',1));

problem.addGoal(MocoInitialActivationGoal('i_act_goal'))

% Minimise Joint Reaction Force
jrf_goal = MocoJointReactionGoal('jrf_cost', 1);
jrf_goal.setJointPath('/jointset/L3_L4_IVDjnt');
jrf_goal.setLoadsFrame('parent');
jrf_goal.setExpressedInFramePath('/bodyset/lumbar4');
measures = StdVectorString();
measures.add("moment-z");
jrf_goal.setReactionMeasures(measures);
problem.addGoal(jrf_goal);

% Bushing - Use MocoOutputGoal once the Bushings have outputs added in future release. Until then
% add bushing to 3DoF joints and it will make joint stiffer. How it will
% affect kin constraints (?)

%% Solver

solver = study.initCasADiSolver();
solver.set_num_mesh_intervals(100);
solver.set_verbosity(2);
solver.set_optim_solver('ipopt');
solver.set_optim_convergence_tolerance(1e-3);
solver.set_optim_constraint_tolerance(1e-4);
solver.set_optim_max_iterations(10000);

% guess = solver.createGuess();
% guess.randomizeAdd();
% solver.setGuess(guess);

%% Display simulation info
disp('RUNNING model: ' + time_stamp)

%% Run simulation
tic;
predicted_solution = study.solve();
toc;

% If failed, unseal
if ~predicted_solution.success()
    predicted_solution.unseal();
    success_tag = 'failed';
elseif predicted_solution.success()
    success_tag = 'success';
end

solution_file = '../OpenSim/Out/' + time_stamp + '_Lumbar.sto';
predicted_solution.write(solution_file);

%% ANALYSIS

states_storage=Storage(solution_file);

% Set ArrayStr
joints = ArrayStr();
% joints.set(0, 'torsojnt');
joints.set(0, 'L1_L2_IVDjnt');
joints.set(1, 'L2_L3_IVDjnt');
joints.set(2, 'L3_L4_IVDjnt');
joints.set(3, 'L4_L5_IVDjnt');
joints.set(4, 'L5_S1_IVDjnt');

on_bodies = ArrayStr();
on_bodies.set(0, 'parent');

in_frames = ArrayStr();
% in_frames.set(0, '/jointset/L1_L2_IVDjnt/lumbar1_offset/');
in_frames.set(0, '/jointset/L1_L2_IVDjnt/lumbar2_offset/');
in_frames.set(1, '/jointset/L2_L3_IVDjnt/lumbar3_offset/');
in_frames.set(2, '/jointset/L3_L4_IVDjnt/lumbar4_offset/');
in_frames.set(3, '/jointset/L4_L5_IVDjnt/lumbar5_offset/');
in_frames.set(4, '/jointset/L5_S1_IVDjnt/sacrum_offset/');

% Get time
time_array = ArrayDouble;
states_storage.getTimeColumn(time_array);

% Set up AnalyzeTool
analyzeTool=AnalyzeTool('../OpenSim/In/Setup/setup_JRF_FR.xml',0);
analyzeTool.setName(time_stamp + '_Moco');
analyzeTool.setInitialTime(0);
analyzeTool.setFinalTime(time_array.getLast);
%             analyzeTool.setStatesStorage(states_storage);
analyzeTool.setStatesFileName(solution_file);
%             analyzeTool.setModel(osim_model);
analyzeTool.setModelFilename(new_model);
analyzeTool.setResultsDir('../OpenSim/Out/JRF_MA/');

JR_Analysis = analyzeTool.updAnalysisSet.get(0);
JR_downCast = JointReaction.safeDownCast(JR_Analysis);
JR_downCast.setEndTime(time_array.getLast);
JR_downCast.setInFrame(in_frames);
JR_downCast.setOnBody(on_bodies);
JR_downCast.setJointNames(joints);

FR = analyzeTool.updAnalysisSet.get(1);
FR.setEndTime(time_array.getLast);

% Print and read back in as bug workaround
analyzeTool.print('runAnalyzeTool.xml');

runTool = AnalyzeTool('runAnalyzeTool.xml');
runTool.run();

jra_filename = ["../OpenSim/Out/JRF_MA/" + time_stamp + "_Moco_JointReaction_ReactionLoads.sto" ];

postPocessingSpineSimData(solution_file, time_stamp, jra_filename);

var_names_table = {'Date_Generated',...
    'flag_weldL1L2', ...
    'flag_weldL2L3', ...
    'flag_weldL3L4',...
    'flag_weldL4L5',...
    'flag_weldL5S1',...
    'offset_weldL1L2', ...
    'offset_weldL2L3', ...
    'offset_weldL3L4',...
    'offset_weldL4L5',...
    'offset_weldL5S1',... 
    'flag_synergies',...
    'l_synergy_constraint_w0',...
    'l_synergy_constraint_w1',...
    'r_synergy_constraint_w0',...
    'r_synergy_constraint_w1',...
    };

txt_table = splitvars(table(string(time_stamp),...
    string(flag_weldL1L2),...
    string(flag_weldL2L3),...
    string(flag_weldL3L4),...
    string(flag_weldL4L5),...
    string(flag_weldL5S1),...
    string(weldL1L2_offset),...
    string(weldL2L3_offset),...
    string(weldL3L4_offset),...
    string(weldL4L5_offset),...
    string(weldL5S1_offset),...
    string(flag_Syngergy),...
    string(weights_l(1)),...
    string(weights_l(2)),...
    string(weights_r(1)),...
    string(weights_r(2)),...
    'VariableNames',var_names_table));

disp(rows2vars(txt_table));

writetable(txt_table, '../OpenSim/In/Models/spine_model_log_table.txt', 'WriteMode', 'Append');