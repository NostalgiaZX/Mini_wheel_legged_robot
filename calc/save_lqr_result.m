fid = fopen("../app/chassis_parameter/" + robot_switch + ".h", "w");
fprintf(fid, "#ifndef PARAMETER_" + upper(robot_switch) + "_H\r\n");
fprintf(fid, "#define PARAMETER_" + upper(robot_switch) + "_H\r\n");
fprintf(fid, "\r\n");
fprintf(fid, '#include "app/wheel_legged_chassis.h"\r\n');
fprintf(fid, '#include "base/common/matrix.h"\r\n');
fprintf(fid, "\r\n");
if robot_switch == "balanced_version"
    ns_param = "chassis_param_balanced";
    ns_fit = "chassis_fit_balanced";
else
    ns_param = "chassis_param";
    ns_fit = "chassis_fit";
end
fprintf(fid, "namespace " + ns_param + " {\r\n");
fprintf(fid, "WheelLeggedChassis::Parameter parameter = {\r\n");
fprintf(fid, "    9.8,\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "    %g,\r\n", p.R_w);
fprintf(fid, "    %g,\r\n", p.R_l);
fprintf(fid, "    %g,\r\n", p.l_c);
fprintf(fid, "    %g,\r\n", p.m_b);
fprintf(fid, "    %g,\r\n", p.m_l);
fprintf(fid, "    %g,\r\n", p.m_w);
fprintf(fid, "\r\n");
fprintf(fid, "    {%g, %g, 0.f},\r\n", p.leg.A, p.leg.B);
fprintf(fid, "    {47.4859884598 / 1000, 5.47 / 1000, 41.5895910739 / 1000,\r\n");
fprintf(fid, "    (210. - 17.1844672395) / 1000, 148. / 1000}};\r\n");
fprintf(fid, "}\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "namespace " + ns_fit + " {\r\n");

outputMatrix(fid, c.K.K00, "K00");
outputMatrix(fid, c.K.K01, "K01");
outputMatrix(fid, c.K.K02, "K02");
outputMatrix(fid, c.K.K10, "K10");
outputMatrix(fid, c.K.K11, "K11");
outputMatrix(fid, c.K.K20, "K20");

outputMatrix(fid, c.A.A00, "A00");
outputMatrix(fid, c.A.A01, "A01");
outputMatrix(fid, c.A.A02, "A02");
outputMatrix(fid, c.A.A10, "A10");
outputMatrix(fid, c.A.A11, "A11");
outputMatrix(fid, c.A.A20, "A20");

outputMatrix(fid, c.B.B00, "B00");
outputMatrix(fid, c.B.B01, "B01");
outputMatrix(fid, c.B.B02, "B02");
outputMatrix(fid, c.B.B10, "B10");
outputMatrix(fid, c.B.B11, "B11");
outputMatrix(fid, c.B.B20, "B20");

fprintf(fid, "}  // namespace " + ns_fit + "\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "#endif // PARAMETER_" + upper(robot_switch) + "_H\r\n");
fclose(fid);

function outputMatrix(fid, matrix, name)
    fprintf(fid, "const float32_t %s_data[%d][%d] = {\r\n", name, size(matrix, 1), size(matrix, 2));
    for i = 1 : size(matrix, 1)
        fprintf(fid, "    {");
        for j = 1 : size(matrix, 2)
            fprintf(fid, "%.3ef", matrix(i, j));
            if (j ~= size(matrix, 2))
                fprintf(fid, ", ");
            end
        end
        fprintf(fid, "}");
        if i ~= size(matrix, 1)
            fprintf(fid, ",\r\n");
        end
    end
    fprintf(fid, "};\r\n");
    fprintf(fid, "const Matrix_f32<%d, %d> %s(%s_data);\r\n", size(matrix, 1), size(matrix, 2), name, name);
    fprintf(fid, "\r\n");
end