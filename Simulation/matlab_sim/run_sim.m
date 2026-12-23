% run_sim.m - runs Task 1 and Task 2, prints the results and saves the plots.
clear; close all
names = {'FOLLOW','TURN OUT','CROSS LANE','ALIGN','PASS CLEAR'};

for task = 1:2
    params
    out  = sim('amr_sim');
    t    = out.tout;
    pose = squeeze(out.pose)';          % true [x y heading]
    est  = squeeze(out.est)';           % EKF  [x y heading]
    state = out.state(:);
    gyro_only = cumsum(out.gyro(:))*dt; % heading if we only integrate the gyro

    done = find(est(:,1) >= p.track_length, 1);
    assert(~isempty(done), 'Task %d did not reach the finish line', task)
    fprintf('Task %d: finished in %.1f s, max EKF position error %.1f cm\n', ...
        task, t(done), 100*max(vecnorm(pose(:,1:2)-est(:,1:2), 2, 2)))

    figure('Name', sprintf('Task %d', task), 'Color', 'w', 'Position', [100 100 900 700])

    subplot(3,1,1); hold on; box on
    if task == 1, tape = [-0.5 0.5]*p.lane_width; else, tape = [-1 0 1]*p.lane_width; end
    for y = tape, plot([0 p.track_length], [y y], 'k', 'LineWidth', 2, 'HandleVisibility', 'off'); end
    if task == 2
        for i = 1:2
            rectangle('Position', [p.box_x(i)-p.box_size/2, p.box_y(i)-p.box_size/2, ...
                p.box_size, p.box_size], 'FaceColor', [0.75 0.55 0.33])
        end
    end
    plot(pose(:,1), pose(:,2), 'b', 'LineWidth', 1.5)
    plot(est(:,1), est(:,2), 'r--', 'LineWidth', 1.2)
    xlabel('x [m]'); ylabel('y [m]'); legend('True path', 'EKF estimate', 'Location', 'northeastoutside')
    title(sprintf('Task %d: path (y axis stretched)', task)); xlim([0 10.5]); ylim([-0.55 0.55])

    subplot(3,1,2); hold on; box on
    plot(t, rad2deg(pose(:,3)), 'b')
    plot(t, rad2deg(est(:,3)), 'r--')
    plot(t, rad2deg(gyro_only), 'Color', [0.2 0.6 0.2])
    xlabel('Time [s]'); ylabel('Heading [deg]'); xlim([0 t(done)])
    legend('True', 'EKF', 'Gyro only', 'Location', 'northeastoutside')

    subplot(3,1,3); box on
    if task == 1
        plot(t, 100*out.lane_err(:)); ylabel('Lane error [cm]')
    else
        stairs(t, state, 'LineWidth', 1.5); ylim([-0.5 4.5]); yticks(0:4); yticklabels(names)
    end
    xlabel('Time [s]'); xlim([0 t(done)]); grid on

    exportgraphics(gcf, sprintf('task%d_results.png', task), 'Resolution', 150)
end
