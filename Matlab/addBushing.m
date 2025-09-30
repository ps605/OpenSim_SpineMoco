function addBushing(osim_model, joint_name, K_tra, B_tra, K_rot, B_rot )
%addBushing Apply Bushing elements to joint frames of specified joints
%   Detailed explanation goes here

import org.opensim.modeling.*

% Locations
parent_body_loc=osim_model.getJointSet.get(joint_name).get_location_in_parent();
parent_body_ori=osim_model.getJointSet.get(joint_name).get_orientation_in_parent();

child_body_loc=osim_model.getJointSet.get(joint_name).getLocationInChild();
child_body_ori=osim_model.getJointSet.get(joint_name).get_orientation();

% Coefficients
bushing_K_tra=Vec3(K_tra(1), K_tra(2), K_tra(3));
bushing_B_tra=Vec3(B_tra(1), B_tra(2), B_tra(3));

bushing_K_rot=Vec3(K_rot(1), K_rot(2), K_rot(3));
bushing_B_rot=Vec3(B_rot(1), B_rot(2), B_rot(3));

% Assign Bushing Force

bushing=BushingForce();
bushing.setName([joint_name '_bushing']);

bushing.setBody1ByName(char(osim_model.getJointSet.get(joint_name).getParentName));
bushing.setBody1BushingLocation(parent_body_loc,parent_body_ori);
bushing.setBody2ByName(char(osim_model.getJointSet.get(joint_name).getBody().getName()));
bushing.setBody2BushingLocation(child_body_loc,child_body_ori)

bushing.set_rotational_damping(bushing_B_rot);
bushing.set_rotational_stiffness(bushing_K_rot);
bushing.set_translational_damping(bushing_B_tra);
bushing.set_translational_stiffness(bushing_K_tra);


osim_model.addForce(bushing);


end

