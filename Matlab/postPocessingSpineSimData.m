function postPocessingSpineSimData(solution_file, time_stamp, jra_filename)
%UNTITLED3 Summary of this function goes here
%   Detailed explanation goes here

flag_plotResultant = false;

coords_to_plot = {'flex_extension',...
    'lat_bending',...
    'axial_rotation'};

muscles_to_plot = { 'IL_R5_l', 'IL_R6_l', 'IL_R7_l', 'IL_R8_l', 'IL_R9_l', 'IL_R10_l', 'IL_R11_l', 'IL_R12_l',...
     'IL_R5_r', 'IL_R6_r','IL_R7_r', 'IL_R8_r', 'IL_R9_r', 'IL_R10_r', 'IL_R11_r', 'IL_R12_r',...
     'rect_abd_l',...
     'rect_abd_r'};

muscle_colours = [215 181 216;
    223 101 176;
    221 28 119;
    152 0 67;
    178 226 226;
    102 194 164;
    44 162 95;
    254 204 92;
    253 141 60;
    240 59 32;
    117 107 177;
    65 182 196;
    44 127 184;
    37 52 148;
    255,247,251;
    236,231,242;
    208,209,230;
    166,189,219;
    116,169,207;
    54,144,192;
    5,112,176;
    4,90,141;
    2,56,88;
    255,255,229;
    247,252,185;
    217,240,163;
    173,221,142;
    120,198,121;
    65,171,93;
    35,132,67;
    0,104,55;
    0,69,41;]./255;

jrf_colours = [215 181 216;
    223 101 176;
    221 28 119;
    152 0 67;
    178 226 226]./255;

jointF_to_plot = {{'L1_L2_IVDjnt_on_lumbar2_in_lumbar2_offset_fx'...
    'L2_L3_IVDjnt_on_lumbar3_in_lumbar3_offset_fx',...
    'L3_L4_IVDjnt_on_lumbar4_in_lumbar4_offset_fx',...
    'L4_L5_IVDjnt_on_lumbar5_in_lumbar5_offset_fx',...
    'L5_S1_IVDjnt_on_sacrum_in_sacrum_offset_fx'},...
    {'L1_L2_IVDjnt_on_lumbar2_in_lumbar2_offset_fy'...
    'L2_L3_IVDjnt_on_lumbar3_in_lumbar3_offset_fy',...
    'L3_L4_IVDjnt_on_lumbar4_in_lumbar4_offset_fy',...
    'L4_L5_IVDjnt_on_lumbar5_in_lumbar5_offset_fy',...
     'L5_S1_IVDjnt_on_sacrum_in_sacrum_offset_fy'},...
    {'L1_L2_IVDjnt_on_lumbar2_in_lumbar2_offset_mz'...
    'L2_L3_IVDjnt_on_lumbar3_in_lumbar3_offset_mz',...
    'L3_L4_IVDjnt_on_lumbar4_in_lumbar4_offset_mz',...
    'L4_L5_IVDjnt_on_lumbar5_in_lumbar5_offset_mz',...
     'L5_S1_IVDjnt_on_sacrum_in_sacrum_offset_mz'}};

%% Coordinates (q)
states = importdata(solution_file);

% Get time
q.time = states.data(:,1);
mus.time = q.time;

%%% Handle q data
for i_coord = 1:numel(coords_to_plot)
    % Get handle of coordinates to plot
    q.pos(:, i_coord) = find(contains(states.colheaders, [coords_to_plot{i_coord} '/value']));
    q.label{1,i_coord} = states.colheaders{q.pos(i_coord)};
    q.data(:, i_coord) = rad2deg(states.data(:,q.pos(i_coord)));

    % Create q plots
    figure (10)
    plot(q.time, q.data(:, i_coord), 'LineWidth',1.5)
    xlabel('Time (s)');
    ylabel('q (deg)');
    hold on;

end

% Add legend
legend(coords_to_plot,...
    'Location','northeastoutside',...
    'Interpreter', 'none',...
    'AutoUpdate', 'off');


% Save plot
saveas(figure(10),"../OpenSim/Out/JRF_MA/" + time_stamp + "_coordinates.tif", 'tif' )
% saveas(figure(10),["../OpenSim/Out/JRF_MA/" + time_stamp + "_coordinates.fig"], 'fig' )
close;


%% Activations (a)
%%% Handle activation data


    for i_mus = 1:numel(muscles_to_plot)

        % Get handle of mus to plot
        mus.pos(:, i_mus) = find(contains(states.colheaders, [muscles_to_plot{i_mus} '/activation']));
        mus.label{1,i_mus} = states.colheaders{mus.pos(i_mus)};
        mus.data(:, i_mus) = states.data(:,mus.pos(i_mus));

        % Create mus plots
        figure (11)
        plot(mus.time, mus.data(:, i_mus), 'LineWidth', 1.5, 'Color', muscle_colours(i_mus,:))
        xlabel('Time (s)');
        ylabel('Activation [0-1]');
        ylim([0 1]);
        hold on;

    end


    % Add legend
    legend(muscles_to_plot(1:end),...
        'Location','northeastoutside',...
        'Interpreter', 'none',...
        'AutoUpdate', 'off');


saveas(figure(11),"../OpenSim/Out/JRF_MA/" + time_stamp + "_activations.tif", 'tif' )
% saveas(figure(11),["../OpenSim/Out/JRF_MA/" + time_stamp + "_activations.fig"], 'fig' )

close;

%% JRA

joint_reaction = importdata(jra_filename);


% Get time
JRA.time = joint_reaction.data(:,1);


%%% Handle q data
i=0;
tiledlayout(2,2)
for i_group = 1:numel(jointF_to_plot)
    nexttile
    joints = jointF_to_plot{i_group};

    for i_joint = 1:numel(joints)
        i= i +1;
        % Get handle of coordinates to plot
        JRA.pos(:, i_joint) = find(contains(joint_reaction.colheaders, joints{i_joint}));
        JRA.label{1,i_joint} = joint_reaction.colheaders{JRA.pos(i_joint)};

        JRA.data(:, i_joint) = joint_reaction.data(:,JRA.pos(i_joint));
        JRA.res(:,i) = joint_reaction.data(:,JRA.pos(i_joint));

        % Create q plots
        plot(JRA.time, JRA.data(:, i_joint), 'LineWidth', 1.5, 'Color', jrf_colours(i_joint,:));
        hold on;
    end
    
     xlabel('Time (s)');
     
     if strcmp(joints{i_joint}(end-1),'f')
        ylabel('JRF (N)');
     else
        ylabel('JRF (Nm)');

     end
end

JRA.data = JRA.res;

if flag_plotResultant == true
    nexttile
    num_joints = numel(joints);

    for i_joint = 1:numel(joints)

        % Plot Resultant Load
        JRA.resultant(:, i_joint) = sqrt(JRA.data(:, i_joint).^2 + JRA.data(:, i_joint + num_joints*1).^2 + JRA.data(:, i_joint + num_joints*2).^2);

        plot(JRA.time, JRA.resultant(:, i_joint), 'LineWidth', 1.5, 'Color', jrf_colours(i_joint,:))
        xlabel('Time (s)');
        ylabel('JRF (N)');
        hold on;
    end
end

% Add legend
legend(joints,...
    'Location','southoutside',...
    'Interpreter', 'none',...
    'AutoUpdate', 'off');

% Save plot
% vector_name = joints{i_joint}(end);
saveas(gcf,"../OpenSim/Out/JRF_MA/" + time_stamp + "_JRF.tif", 'tif' )
% saveas(figure(12),["../OpenSim/Out/JRF_MA/" + time_stamp + "_JRF.fig"], 'fig' )
close all
end