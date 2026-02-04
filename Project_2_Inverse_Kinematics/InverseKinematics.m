function theta_list = InverseKinematics(B_list, Mend, T_desired, theta0)
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    persistent last_theta
    
    n = size(B_list, 2);

   % Pick initial guess
    if nargin >= 4 && ~isempty(theta0)
        theta = theta0(:).';      
    elseif ~isempty(last_theta)
        theta = last_theta;       
    else
        theta = zeros(1,n);    
    end

    err_omg = 0.001; % Parameter that you could change
    err_v = 0.001; % Parameter that you could change
    max_iterations = 50; % Parameter that you could change

    % Initialization
    theta_list = theta;
    T_current = ForwardKinematics(Mend, B_list, theta_list);
    T_err = invertT(T_current) * T_desired;
    se3mat = logm(T_err);
    Vb = [se3mat(3,2); se3mat(1,3); se3mat(2,1); se3mat(1:3,4)];


    iterations = 0;
    exit_condition = ((norm(Vb(1:3)) < err_omg) && (norm(Vb(4:6)) < err_v)) ...
                     || (iterations > max_iterations);

    while ~exit_condition
        Jb = makeBodyJacobian(B_list, theta_list);
        theta_list = theta_list + (pinv(Jb) * Vb)';

        T_current = ForwardKinematics(Mend, B_list, theta_list);
        T_err = invertT(T_current) * T_desired;
        se3mat = logm(T_err);
        Vb = [se3mat(3,2); se3mat(1,3); se3mat(2,1); se3mat(1:3,4)];

        iterations = iterations + 1;
        exit_condition = ((norm(Vb(1:3)) < err_omg) && (norm(Vb(4:6)) < err_v)) ...
                         || (iterations > max_iterations);
    end

    % Wrap into [-pi, pi]
    theta_list = wrapToPi(theta_list);
    last_theta = theta_list;

    % Print iteration count
    fprintf('IK finished in %d iterations\n', iterations);
    
end
