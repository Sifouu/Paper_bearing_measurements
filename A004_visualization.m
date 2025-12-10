% This code visualizes and compares true and estimated positions, velocities, and attitudes from different observers.
% It generates plots showing position estimates vs. true values, estimation errors, and 3D trajectorie.

close all;
clc;

display('_______________________________________________________________')
display('---> I plot the results...')
display('_______________________________________________________________')



ylim_up = max([max(p_I_imu(1,:))  max(p_I_hat2(2,:)) max(p_I_hat3(3,:))]);
ylim_down = min([min(p_I_imu(1,:))  min(p_I_hat2(2,:)) min(p_I_hat3(3,:))]);
% Compare True and estimated position AXIS BY AXIS
figure(1)
    % x-Axis
    subplot(3, 1, 1);
        plot(time_imu, p_I_imu(1,:),'-','LineWidth', 1.5,'color','red','DisplayName', '$p_x^{\mathcal{I}}$','color','k');
        hold on;
        plot(time_imu, p_I_hat2(1,:), '--','LineWidth', 1.5,'DisplayName', '$\hat{p}_x^{\mathcal{I}}$ (DB)','color','blue');
        plot(time_imu, p_I_hat3(1,:), '--','LineWidth', 1.5,'DisplayName', '$\hat{p}_x^{\mathcal{I}}$ (SB)','color','red');
        xlabel('Time (s)','interpreter','latex');
        legend('show','Interpreter', 'latex', 'FontSize', 11,'NumColumns', 2);
        grid on;
        ylim([ylim_down, ylim_up+4])
    % y-Axis
    subplot(3, 1, 2);
    plot(time_imu, p_I_imu(2,:),'-','LineWidth', 1.5,'color','red','DisplayName','$p_y^{\mathcal{I}}$','color','k');
    hold on;
    plot(time_imu, p_I_hat2(2,:), '--','LineWidth', 1.5,'color','red','DisplayName', '$\hat{p}_x^{\mathcal{I}}$ (DB)','color','blue');
    plot(time_imu, p_I_hat3(2,:), '--','LineWidth', 1.5,'color','green','DisplayName', '$\hat{p}_x^{\mathcal{I}}$ (SB)','color','red');
    xlabel('Time (s)','interpreter','latex');
    %legend('show', 'Interpreter', 'latex', 'FontSize', 11,'NumColumns', 2);
    grid on;    

    % z-Axis
    subplot(3, 1, 3);
    plot(time_imu, p_I_imu(3,:),'-','LineWidth', 1.5,'color','red','DisplayName','$p_z^{\mathcal{I}}$','color','k');
    hold on;
    plot(time_imu, p_I_hat2(3,:), '--','LineWidth', 1.5,'DisplayName', '$\hat{p}_x^{\mathcal{I}}$ (DB)','color','blue');
    plot(time_imu, p_I_hat3(3,:), '--','LineWidth', 1.5,'DisplayName', '$\hat{p}_x^{\mathcal{I}}$ (SB)','color','red');
    xlabel('Time (s)','interpreter','latex');
    %legend('show', 'Interpreter', 'latex', 'FontSize', 11,'NumColumns', 2);
    grid on;
   
    saveas(figure(1), 'figures/Simulation_Normal_ED_inertial_frame_real_and_estimated_position_bearing_observer_DB_and_SB', 'png');


% Plot the norm of the estimation errors on the position and the velocity  
figure(2)
set(gcf,'Position',[ 409    85   831   793])
    subplot(2, 2, 1);
            plot(time_imu,Error_position2,'LineWidth', 1.5,'DisplayName','Double Bearings','color','blue');
            hold on
            plot(time_imu,Error_position3,'LineWidth', 1.5,'DisplayName','Single Bearing','color','red');
            legend('show','interpreter','latex', 'FontSize', 12);
            grid on
          xlabel('Time (s)','interpreter', 'latex');
            ylabel('$\|p^{\mathcal{I}}-\hat{p}^{\mathcal{I}}\|$','interpreter','latex','FontSize',15)
    subplot(2, 2, 2);
            plot(time_imu,Error_velocity2,'LineWidth', 1.5,'DisplayName','DB','color','blue');
            hold on
            plot(time_imu,Error_velocity3,'LineWidth', 1.5,'DisplayName','SB','color','red');
            ylabel('$\|v^{\mathcal{I}}-\hat{v}^{\mathcal{I}}\|$','interpreter','latex','FontSize',15)
            grid on
            xlabel('Time (s)','interpreter', 'latex');
    subplot(2,2,3)
            plot(time_imu,Error_attitude2,'LineWidth', 1.5,'DisplayName','DB','color','blue');
            hold on
            plot(time_imu,Error_attitude3,'LineWidth', 1.5,'DisplayName','SB','color','red');
            ylabel('$\mathrm{trace}(I_3-R\hat{R}^{\top})$','interpreter','latex','FontSize',13)
            grid on
            xlabel('Time (s)','interpreter', 'latex');

    subplot(2,2,4)
        x_lim_below = min ([min(p_I_imu(1,:)),min(p_I_hat2(1,:)),min(p_I_hat3(1,:))])-0.1;
        x_lim_up    = max ([max(p_I_imu(1,:)),max(p_I_hat2(1,:)),max(p_I_hat3(1,:))])+0.1;
        y_lim_below = min ([min(p_I_imu(2,:)),min(p_I_hat2(2,:)),min(p_I_hat3(2,:))])-0.1;
        y_lim_up    = max ([max(p_I_imu(2,:)),max(p_I_hat2(2,:)),max(p_I_hat3(2,:))])+0.1;
        z_lim_below = min ([min(p_I_imu(3,:)),min(p_I_hat2(3,:)),min(p_I_hat3(3,:))])-0.1;
        z_lim_up    = max ([max(p_I_imu(3,:)),max(p_I_hat3(3,:)),max(p_I_hat3(3,:))])+0.1;
        % time_near_convergence = (time_imu(end)-1)/dt_imu;
        view_angle_azimuth    =  -127.5000;%290.3;   % Azimuth angle in degrees
        view_angle_elevation  = 37.2;%47.08; % Elevation angle in degrees
        set(gca,'XLim',[x_lim_below  x_lim_up],'YLim',[y_lim_below  y_lim_up],'ZLim',[z_lim_below  z_lim_up])
   
        plot3(p_I_imu(1,:),p_I_imu(2,:),p_I_imu(3,:),'LineWidth', 5,'color', 'y','DisplayName','$p^{\mathcal{I}}$')
        hold on
        plot3(p_I_hat2(1,:),p_I_hat2(2,:),p_I_hat2(3,:),'-','LineWidth', 1.33,'color', 'blue')
        plot3(p_I_hat3(1,:),p_I_hat3(2,:),p_I_hat3(3,:),'-','LineWidth', 1.33,'color', 'red')
        %legend_3D = legend('show','interpreter','latex','location','best','FontSize',12,'Position',[0.5322    0.6645    0.3474    0.1961])
        xlabel('x-axis','interpreter','latex')
        ylabel('y-axis','interpreter','latex')
        zlabel('z-axis','interpreter','latex')
        grid on
        legend('$p^{\mathcal{I}}$','Interpreter', 'latex', 'FontSize', 11,'NumColumns', 2,'Position',[0.7937 0.3432 0.0788 0.0273]);
        view(view_angle_azimuth ,view_angle_elevation )%-496, 8);


    saveas(figure(2), 'figures/Simulation_Normal_ED_estimation_errors_bearing_observer_DB_and_SB', 'png');

    figure(3)
        subplot(3,1,1)
        plot(time_magnetometer,m_B_mag(1,:),'LineWidth', 1.5)
        hold on
        plot(time_imu,m_B_hat3(1,:),'LineWidth', 1.5)
        legend('$m^{\mathcal{B}}_x$','$\hat{m}^{\mathcal{B}}_x$','interpreter','latex','FontSize',14,'location','best','NumColumns', 2)
        grid on
        xlabel('Time (s)','interpreter', 'latex');

        subplot(3,1,2)
        plot(time_magnetometer,m_B_mag(2,:),'LineWidth', 1.5)
        hold on
        plot(time_imu,m_B_hat3(2,:),'LineWidth', 1.5)
        legend('$m^{\mathcal{B}}_y$','$\hat{m}^{\mathcal{B}}_y$','interpreter','latex','FontSize',14,'location','best','NumColumns', 2)
        grid on
        xlabel('Time (s)','interpreter', 'latex');

        subplot(3,1,3)
        plot(time_magnetometer,m_B_mag(3,:),'LineWidth', 1.5)
        hold on
        plot(time_imu,m_B_hat3(3,:),'LineWidth', 1.5)
        legend('$m^{\mathcal{B}}_z$','$\hat{m}^{\mathcal{B}}_z$','interpreter','latex','FontSize',14,'location','best','NumColumns', 2)
        grid on
        xlabel('Time (s)','interpreter', 'latex');
        saveas(figure(3), 'figures/Simulation_Normal_ED_magnetic_vector_measurement_SB', 'png');   
%%

% Plot trace(P) convergence for both observers
figure(4)
set(gcf,'Position',[ 409    85   900   450])
    subplot(1, 2, 1);
        plot(time_imu, trace_P2(2:end),'LineWidth', 2,'color','blue')
        hold on
        grid on
        xlabel('Time (s)','interpreter', 'latex', 'FontSize', 12);
        ylabel('$\mathrm{trace}(P)$','interpreter','latex','FontSize',15)
        title('Double Bearing (DB) Observer','interpreter','latex','FontSize',14)
        xlim([0 max(time_imu)])
        
    subplot(1, 2, 2);
        plot(time_imu, trace_P3(2:end),'LineWidth', 2,'color','red')
        hold on
        grid on
        xlabel('Time (s)','interpreter', 'latex', 'FontSize', 12);
        ylabel('$\mathrm{trace}(P)$','interpreter','latex','FontSize',15)
        title('Single Bearing (SB) Observer','interpreter','latex','FontSize',14)
        xlim([0 max(time_imu)])

    saveas(figure(4), 'figures/Simulation_Normal_ED_trace_P_convergence_DB_and_SB', 'png');

% Combined plot for comparison
figure(5)
set(gcf,'Position',[ 409    285   700   400])
    plot(time_imu, trace_P2(2:end),'LineWidth', 2,'DisplayName','DB Observer','color','blue')
    hold on
    plot(time_imu, trace_P3(2:end),'LineWidth', 2,'DisplayName','SB Observer','color','red')
    grid on
    xlabel('Time (s)','interpreter', 'latex', 'FontSize', 12);
    ylabel('$\mathrm{trace}(P)$','interpreter','latex','FontSize',15)
    title('State Covariance Convergence','interpreter','latex','FontSize',14)
    legend('show','interpreter','latex', 'FontSize', 12,'location','best')
    xlim([0 max(time_imu)])
    
    saveas(figure(5), 'figures/Simulation_Normal_ED_trace_P_combined_DB_and_SB', 'png');
%%
