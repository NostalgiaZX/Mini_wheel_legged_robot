fid = fopen("../app/_robot_switch.h","w");

fprintf(fid, "#ifndef RM_WHEEL_LEGGED_ROBOT_APP_ROBOT_SWITCH_H_\r\n");
fprintf(fid, "#define RM_WHEEL_LEGGED_ROBOT_APP_ROBOT_SWITCH_H_\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "// --- [BEGIN] switch your robot manually [BEGIN] ---\r\n");
fprintf(fid, "// options:  \r\n");

for i = 1:length(robot_switch_options)
    fprintf(fid, "//      ROBOT_%-17s %s\r\n", ...
        upper(robot_switch_options(i,2)), ...
        robot_switch_options(i,1));
end
fprintf(fid, "#define ROBOT_" + upper(robot_switch) + " true\r\n");
fprintf(fid, "// ----- [END] switch your robot manually [END] -----\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "// Only chassis controller for testing\r\n");
fprintf(fid, "// #define NO_GIMBAL\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "\r\n");
for i = 1:length(robot_switch_options)
    fprintf(fid, "#ifndef ROBOT_" + upper(robot_switch_options(i,2)) + "  // " + robot_switch_options(i,1) + "\r\n");
    fprintf(fid, "#define ROBOT_" + upper(robot_switch_options(i,2)) + " false\r\n");
    fprintf(fid, "#else\r\n");
    fprintf(fid, "#define CHASSIS_PARAMETER_PATH ""./chassis_parameter/" + robot_switch_options(i,2) + ".h""\r\n");
    fprintf(fid, "#endif\r\n");
end
fprintf(fid, "\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "#endif  // RM_WHEEL_LEGGED_ROBOT_APP_ROBOT_SWITCH_H_\r\n");
fclose(fid);