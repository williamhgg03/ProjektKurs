function c = plot_colors()
%PLOT_COLORS The colours every figure uses, so the same thing looks the same.
c.tof = [0.850 0.325 0.098];     % ToF: the measured (true) position
c.kf = [0.000 0.447 0.741];      % Kalman filter estimate
c.ref = [0.15 0.15 0.15];        % reference
c.left = [0.494 0.184 0.556];    % left motor
c.right = [0.466 0.674 0.188];   % right motor
c.tofOn = [0.000 0.447 0.741];   % runs with the ToF in the controller
c.tofOff = [0.929 0.694 0.125];  % runs without
c.turnLeft = [0.850 0.325 0.098];   % left turns
c.turnRight = [0.000 0.447 0.741];  % right turns
c.move = [0.5 0.5 0.5];          % shading: moving phase
c.notBalancing = [0.9 0.2 0.2];  % shading: fallen or fault
end
