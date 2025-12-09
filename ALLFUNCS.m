% This script defines a class containing all the functions needed for the 
% simulation of the bearing Riccati-based observer.

classdef ALLFUNCS
    methods(Static)
         function norm_error = compute_the_norm_geometric_error_two_vectors(v1, R1, v2, R2)
            norm_error = [];

            if length(v1) == length(v2) &&  iscell(R1) && iscell(R2)
                for i = 1:length(v1)
                    norm_error = [norm_error, norm(v2(:, i) - R2{i}*R1{i}'*v1(:, i))];
                end
            else
                error('Cannot compute the norm error: v1 and v2 do not have the same length');
            end
        end



        function Rexp=Rexp(x)

            if x==0
              Rexp=eye(3);
            else
              Rexp=eye(3) + sin(norm(x)) * ALLFUNCS.skew(x)/norm(x)+ (1 - cos(norm(x))) * ALLFUNCS.skew(x)^2/(norm(x)^2);
            end
        end
        
        % This function returns the skew-symmetric matrix of a vector.
        % Input:
        %   v - a 3x1 vector
        % Output:
        %   S - the corresponding 3x3 skew-symmetric matrix
        function S = skew(v)
            S = [  0   -v(3)  v(2);
                   v(3)   0   -v(1);
                  -v(2)  v(1)   0 ];
        end

        % This function used for the pseudo attitude dynamics.
        % Input:
        %   alpha - the input angle (in radians)
        % Output:
        %   y - the output of the sincc function
        function y = sincc(alpha)
            if alpha == 0
                y = 1;  % Handle the singularity at alpha = 0
            else
                y = sin(alpha) ./ alpha;
            end
        end

        % This function downsamples the input data to a desired frequency.
        % Inputs:
        %   v - input data (matrix or cell array)
        %   frequency_of_v - original frequency of the data
        %   desired_frequency - desired downsampled frequency
        % Output:
        %   v_sampled - downsampled data
        function v_sampled = downsample_my_data(v, frequency_of_v, desired_frequency)
            sampling_step = round(frequency_of_v / desired_frequency);
            
            if ~iscell(v) % If v is not a cell array
                v_sampled = [];
                for i = 1:sampling_step:length(v)
                    v_sampled = [v_sampled, v(:, i)];
                end
            else % If v is a cell array
                v_sampled = cell(1, 1);
                j = 1;
                for i = 1:sampling_step:length(v)
                    v_sampled{j} = v{i};
                    j = j + 1;
                end
            end
        end

        % This function defines the R_bar matrix as described in Martin's paper.
        % Inputs:
        %   v1, v2, v11, v22
        % Output:
        %   R_bar - the resulting matrix
        function R_bar = define_R_Martin(v1, v2, v11, v22)
            R_bar = [v1/norm(v11), ...
                     cross(v1, v2)/norm(cross(v11, v22)), ...
                     cross(v1, cross(v1, v2))/norm(cross(v11, cross(v11, v22)))];
        end

        % This function computes the norm of the error between two vectors.
        % Inputs:
        %   v1, v2 - input vectors (should have the same length)
        % Output:
        %   norm_error - the norm of the error between corresponding elements of v1 and v2
        function norm_error = compute_the_norm_error_two_vectors(v1, v2)
            norm_error = [];
            if length(v1) == length(v2)
                for i = 1:length(v1)
                    norm_error = [norm_error, norm(v1(:, i) - v2(:, i))];
                end
            else
                error('Cannot compute the norm error: v1 and v2 do not have the same length');
            end
        end

        % This function computes the error between two rotation matrices over time.
        % Inputs:
        %   M_real - cell array of actual rotation matrices
        %   M_hat - cell array of estimated rotation matrices
        %   time_imu - time vector corresponding to the IMU measurements
        % Output:
        %   matrix_error - the trace error between M_real and M_hat over time
        function matrix_error = compute_the_error_two_matrices(M_real, M_hat, time_imu)
            if iscell(M_real) && iscell(M_hat)
                matrix_error = [];
                for i = 1:length(time_imu)
                    matrix_error = [matrix_error, trace(eye(3) - M_real{i} * M_hat{i}')];
                end
            else
                error('Cannot compute the attitude error: M_real and M_hat should be cell arrays');
            end
        end

        
        % clearButKeep  Clear the Command Window but re-display one message.
        %   clearButKeep(MSG) does clc, then prints MSG on the first line.
        function clearButKeep(i_test)
            % Clear everything
            clc
            display('---------------Monte Carlo Tests----------------');
              disp(['----------------test number: ' num2str(i_test) '-----------------']);
        end

        % To project the estimated attitude on SO3 using SVD
        function R_hat=project_on_SO3(x_hat)
            R_bar     = (reshape(x_hat,3,3))';
             % Ensure the estimated rotation matrix remains orthogonal
            [U, ~, M] = svd(R_bar);
            D         = diag([1,1,det(U*M')]);
            R_hat     = U*D*M';
        end

        % To reinitialize the estimate state x after projection of R on
        % SO(3)
        function x=reinitialize_x(R_hat)
            R_hat_transpose = R_hat';
            x               = R_hat_transpose(:);
        end
    end
end