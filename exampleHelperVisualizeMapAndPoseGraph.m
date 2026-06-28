function exampleHelperVisualizeMapAndPoseGraph(omap, pGraph, ax)
% exampleHelperVisualizeMapAndPoseGraph Visualize 3D occupancy map and pose graph
%   exampleHelperVisualizeMapAndPoseGraph(omap, pGraph, ax) displays the
%   3D occupancy map and overlays the estimated robot trajectory from the
%   pose graph.

if nargin < 3 || isempty(ax) || ~isvalid(ax)
    figure;
    ax = newplot;
end

% Make axis current
axes(ax);
cla(ax);

% Show 3D occupancy map
show(omap, 'Parent', ax);
hold(ax, 'on');

% Overlay pose graph trajectory
if pGraph.NumNodes > 1
    nodes = pGraph.nodes;

    % Plot trajectory line
    plot3(ax, nodes(:,1), nodes(:,2), nodes(:,3), ...
        'b-', 'LineWidth', 1.5);

    % Plot node positions
    scatter3(ax, nodes(:,1), nodes(:,2), nodes(:,3), ...
        20, 'r', 'filled');

    % Mark start and end
    scatter3(ax, nodes(1,1),   nodes(1,2),   nodes(1,3),   ...
        80, 'g', 'filled', 'DisplayName', 'Start');
    scatter3(ax, nodes(end,1), nodes(end,2), nodes(end,3), ...
        80, 'm', 'filled', 'DisplayName', 'End');

    % Draw loop closure edges
    edges = pGraph.edges;
    if ~isempty(edges)
        for e = 1:size(edges,1)
            n1 = edges(e,1);
            n2 = edges(e,2);
            if abs(n1-n2) > 5 && n1 <= size(nodes,1) && n2 <= size(nodes,1)
                % Loop closure edge (non-sequential)
                plot3(ax, [nodes(n1,1) nodes(n2,1)], ...
                          [nodes(n1,2) nodes(n2,2)], ...
                          [nodes(n1,3) nodes(n2,3)], ...
                    'g--', 'LineWidth', 1);
            end
        end
    end
end

% Labels and formatting
xlabel(ax, 'X (m)');
ylabel(ax, 'Y (m)');
zlabel(ax, 'Z (m)');
title(ax, sprintf('3D Map — Nodes: %d', pGraph.NumNodes));
view(ax, 20, 50);
grid(ax, 'on');
hold(ax, 'off');
drawnow;

end
