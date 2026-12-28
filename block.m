%% Generate Clean Block Diagram for Report (Req. 4 & 5)
clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
fig_dir = fullfile(script_dir, 'figures');
if ~isfolder(fig_dir), mkdir(fig_dir); end

fig = figure('Color', 'w', 'Position', [100 100 960 380]);
ax = axes('Position', [0.02 0.05 0.96 0.90]);
hold on; axis off; xlim([0 100]); ylim([0 42]);


drawSum = @(xc,yc,r) rectangle('Position', [xc-r yc-r 2*r 2*r], 'Curvature', [1 1], ...
    'FaceColor', 'w', 'EdgeColor', 'k', 'LineWidth', 1.3);

drawArrow = @(x1,y1,x2,y2) quiver(x1, y1, x2-x1, y2-y1, 0, ...
    'Color', 'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.45);


y0 = 24;
text(2, y0+2.5, 'r(t) = \Delta\omega_{ref}', 'FontSize', 9, 'FontWeight', 'bold');
drawArrow(2, y0, 10, y0);


drawSum(12, y0, 2);
text(9.3, y0+1.8, '+', 'FontSize', 10, 'FontWeight', 'bold');
text(13.2, y0-3.2, '-', 'FontSize', 11, 'FontWeight', 'bold');
drawArrow(14, y0, 20, y0);
text(16.5, y0+2.2, 'e(t)', 'FontSize', 9);


drawBox(20, y0-4, 13, 8, {'PI Controller', 'K_p + K_i/s'}, [0.90 0.95 1.0]);
drawArrow(33, y0, 39, y0);


drawBox(39, y0-4, 12, 8, {'Saturation', '\pm15 V'}, [1.0 0.92 0.88]);
drawArrow(51, y0, 56, y0);
text(53.5, y0+2.2, 'u(t)', 'FontSize', 9);


drawSum(58, y0, 2);
text(55.2, y0+1.8, '-', 'FontSize', 11, 'FontWeight', 'bold');
text(59.5, y0-3.2, '+', 'FontSize', 10, 'FontWeight', 'bold');
drawArrow(60, y0, 64, y0);


drawBox(64, y0-4, 10, 8, {'Brake Coil', '1 / (Ls+R)'}, [0.95 0.95 0.95]);
drawArrow(74, y0, 79, y0);
text(76.3, y0+2.2, '\Delta i', 'FontSize', 9);


drawSum(81, y0, 2);
text(78.2, y0+1.8, '-', 'FontSize', 11, 'FontWeight', 'bold');
text(82.4, y0+3.2, '+', 'FontSize', 10, 'FontWeight', 'bold');
text(76.2, y0-2.5, 'K_t', 'FontSize', 8.5, 'FontAngle', 'italic');

drawArrow(81, 37, 81, y0+2);
text(81, 39.2, 'Disturbance d(t) = \Delta T_d(t)', 'HorizontalAlignment', 'center', ...
    'FontSize', 9.5, 'FontWeight', 'bold', 'Color', [0.75 0 0]);

drawArrow(83, y0, 86, y0);
drawBox(86, y0-4, 10, 8, {'Rotor', '1 / (Js+b)'}, [0.95 0.95 0.95]);
drawArrow(96, y0, 99.5, y0);
text(97.5, y0+3.0, 'y(t)=\Delta\omega', 'HorizontalAlignment', 'center', 'FontSize', 9, 'FontWeight', 'bold');


plot([97.5 97.5], [y0 12], 'k', 'LineWidth', 1.2);
plot([97.5 76], [12 12], 'k', 'LineWidth', 1.2);
drawBox(68, 9.5, 8, 5, {'Back-EMF', 'K_e'}, [0.96 0.96 0.88]);
plot([68 58], [12 12], 'k', 'LineWidth', 1.2);
drawArrow(58, 12, 58, y0-2);

plot([97.5 97.5], [12 4], 'k', 'LineWidth', 1.2);
plot([97.5 12], [4 4], 'k', 'LineWidth', 1.2);
drawArrow(12, 4, 12, y0-2);
text(52, 5.8, 'Unity Speed Feedback (Quartz Reference Comparator)', 'HorizontalAlignment', 'center', 'FontSize', 8.5);

title('Closed-Loop Block Diagram Showing Actuator Saturation and External Torque Disturbance Entry', 'FontSize', 10.5);
print(fig, fullfile(fig_dir, 'fig0_block_diagram.png'), '-dpng', '-r300');
fprintf('Block diagram saved to: %s\n', fullfile(fig_dir, 'fig0_block_diagram.png'));

%% Local Function
function drawBox(x, y, w, h, txt, col)
    rectangle('Position', [x y w h], 'FaceColor', col, 'EdgeColor', 'k', 'LineWidth', 1.3);
    text(x + w/2, y + h/2, txt, 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'middle', 'FontSize', 9, 'FontWeight', 'bold');
end