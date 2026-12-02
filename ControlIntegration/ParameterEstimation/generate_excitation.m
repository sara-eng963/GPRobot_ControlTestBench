function [t, qd] = generate_excitation(experimentType, Ts)
% GENERATE_EXCITATION Generate velocity identification profiles.
%
% Output:
%   t  - Time vector [s]
%   qd - Joint velocity reference [rad/s]

switch experimentType

    case 1
        % E01 - Original velocity step (regression baseline)
        t = (0:Ts:3)';
        qd = zeros(size(t));
        qd(t >= 0.5 & t < 2) = 0.2;

    case 2
        % E02 - Bidirectional speed staircase
        t = (0:Ts:14)';

        tk = [0 1 3 5 7 9 11 13 14];
        vk = [0 0.1 0.2 0.3 -0.1 -0.2 -0.3 0 0];

        qd = interp1(tk, vk, t, 'previous');

    case 3
        % E03 - Variable acceleration ramps
        t = (0:Ts:12)';

        tk = [0 1 3 4 5 6 9 10 11 12];
        vk = [0 0 0.3 0.3 0 0 -0.3 -0.3 0 0];

        qd = interp1(tk, vk, t, 'linear');

    case 4
        % E04 - Sinusoidal frequency sweep
        T = 20;
        t = (0:Ts:T)';

        A = 0.2;       % Amplitude [rad/s]
        f0 = 0.1;      % Initial frequency [Hz]
        f1 = 3.0;      % Final frequency [Hz]

        k = (f1-f0)/T;
        phase = 2*pi*(f0*t + 0.5*k*t.^2);

        % Smooth start and stop
        envelope = min(1, min(t, T-t));

        qd = A*envelope.*sin(phase);

    case 5
        % E05 - Independent validation profile
        t = (0:Ts:12)';

        tk = [0 1 2 4 5 6 8 9 10 11 12];
        vk = [0 0 0.15 0.15 -0.25 -0.25 ...
              0.1 0.3 -0.15 0 0];

        qd = interp1(tk, vk, t, 'linear');

    otherwise
        error('Invalid experiment type: %d', experimentType);

end

qd = qd(:);

end