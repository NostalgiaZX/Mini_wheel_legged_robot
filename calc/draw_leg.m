function draw_leg(length)
    % 定义连杆长度
    % 注意：默认为相似构型
    A = 250;  % 大腿长度
    B = 300;  % 小腿长度
    a = 100;  % 髋关节四连杆大腿长度
    b = 120;  % 髋关节四连杆小腿长度
    m = A - a;  % 膝关节四连杆长杆长度
    n = 60;  % 膝关节四连杆短杆长度
    % 定义自变量
    syms l;  % 腿长
    % 解大腿-小腿-腿长三角形
    alpha = acos((B*B + l*l - A*A) / (2*B*l));
    beta = acos((A*A + l*l - B*B) / (2*A*l));
    theta = acos((A*A + B*B - l*l) / (2*A*B));
    % 以髋关节为原点建立平面直角坐标系
    wheel.x = 0;
    wheel.y = -l;
    knee.x = -(A * sin(beta));
    knee.y = -(A * cos(beta));
    hip_link_wheel.x = 0;
    hip_link_wheel.y = -l / (A/a);
    hip_link_knee.x = -(a * sin(beta));
    hip_link_knee.y = -(a * cos(beta));
    % 解膝关节四连杆
    gamma = 150 / 180 * pi - theta - beta;
    knee_link_lower.x = knee.x - n * sin(gamma);
    knee_link_lower.y = knee.y + n * cos(gamma);
    knee_link_upper.x = knee_link_lower.x + hip_link_knee.x - knee.x;
    knee_link_upper.y = knee_link_lower.y + hip_link_knee.y - knee.y;

    % 作图
    figure;
    f_alpha = matlabFunction(alpha);
    f_beta = matlabFunction(beta);

    alpha = f_alpha(l);
    beta = f_beta(l);

    f_wheel_y = matlabFunction(wheel.y);
    f_knee_x = matlabFunction(knee.x);
    f_knee_y = matlabFunction(knee.y);
    f_hip_link_wheel_y = matlabFunction(hip_link_wheel.y);
    f_hip_link_knee_x = matlabFunction(hip_link_knee.x);
    f_hip_link_knee_y = matlabFunction(hip_link_knee.y);
    f_knee_link_lower_x = matlabFunction(knee_link_lower.x);
    f_knee_link_lower_y = matlabFunction(knee_link_lower.y);
    f_knee_link_upper_x = matlabFunction(knee_link_upper.x);
    f_knee_link_upper_y = matlabFunction(knee_link_upper.y);

    l = length * 1000;
    wheel.y = f_wheel_y(l);
    knee.x = f_knee_x(l);
    knee.y = f_knee_y(l);

    hip_link_wheel.y = f_hip_link_wheel_y(l);
    hip_link_knee.x = f_hip_link_knee_x(l);
    hip_link_knee.y = f_hip_link_knee_y(l);
    knee_link_lower.x = f_knee_link_lower_x(l);
    knee_link_lower.y = f_knee_link_lower_y(l);
    knee_link_upper.x = f_knee_link_upper_x(l);
    knee_link_upper.y = f_knee_link_upper_y(l);

    % 小腿
    plot([knee_link_lower.x, knee.x, wheel.x], [knee_link_lower.y, knee.y, wheel.y]); hold on;
    % 膝关节四连杆上
    plot([knee_link_lower.x, knee_link_upper.x], [knee_link_lower.y, knee_link_upper.y]);
    % 膝关节四连杆-髋关节四连杆
    plot([knee_link_upper.x, hip_link_knee.x, hip_link_wheel.x], [knee_link_upper.y, hip_link_knee.y, hip_link_wheel.y]);
    % 大腿
    plot([0, knee.x], [0, knee.y]);
    % 髋关节四连杆右上
    plot([0, -hip_link_knee.x], [0, hip_link_knee.y]);
    % 髋关节四连杆右下
    plot([hip_link_wheel.x, -hip_link_knee.x], [hip_link_wheel.y, hip_link_knee.y]);

    hold off;

    axis equal;
    axis([-300, 200, -600, 100]);
end