fid = fopen("../app/chassis_parameter/" + robot_switch + ".h", "w");
fprintf(fid, "#ifndef RM_FRAME_APP_CHASSIS_PARAMETER_" + upper(robot_switch) + "_H_\r\n");
fprintf(fid, "#define RM_FRAME_APP_CHASSIS_PARAMETER_" + upper(robot_switch) + "_H_\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "#include <Eigen/Dense>\r\n\r\n");
fprintf(fid, "namespace ChassisFit {\r\n");
fprintf(fid, "Eigen::Matrix<float, 4, 10> K00;\r\n");
fprintf(fid, "Eigen::Matrix<float, 4, 10> K01;\r\n");
fprintf(fid, "Eigen::Matrix<float, 4, 10> K10;\r\n");
fprintf(fid, "Eigen::Matrix<float, 4, 10> K20;\r\n");
fprintf(fid, "Eigen::Matrix<float, 4, 10> K11;\r\n");
fprintf(fid, "Eigen::Matrix<float, 4, 10> K02;\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 10> A00;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 10> A01;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 10> A10;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 10> A20;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 10> A11;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 10> A02;\r\n");
fprintf(fid, "\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 4> B00;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 4> B01;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 4> B10;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 4> B20;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 4> B11;\r\n");
fprintf(fid, "Eigen::Matrix<float, 10, 4> B02;\r\n");
fprintf(fid, "}\r\n\r\n");
fprintf(fid, "void MatrixInitialize() {\r\n");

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

fprintf(fid, "}\r\n\r\n");

fprintf(fid, "#endif  // RM_FRAME_APP_CHASSIS_PARAMETER_" + upper(robot_switch) + "_H_\r\n");
fclose(fid);

function outputMatrix(fid, matrix, name)
    fprintf(fid, "const float32_t %s_data[%d][%d] = {", name, size(matrix, 1),
            size(matrix, 2));
for
  i = 1 : size(matrix, 1) fprintf(fid, "{");
    for
      j = 1 : size(matrix, 2) fprintf(fid, "%.3ef", matrix(i, j));
    if (j ~ = size(matrix, 2))
      fprintf(fid, ", ");
    end end fprintf(fid, "}");
    if i
      ~ = size(matrix, 1) fprintf(fid, ",");
    end end fprintf(fid, "};\r\n");
    end