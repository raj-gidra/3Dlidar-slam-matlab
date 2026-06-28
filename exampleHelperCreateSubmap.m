function submap = exampleHelperCreateSubmap(lidarScans2d, pGraph, count, nScansPerSubmap, maxLidarRange)
% exampleHelperCreateSubmap Create a 2D occupancy submap from recent scans
%   submap = exampleHelperCreateSubmap(lidarScans2d, pGraph, count,
%   nScansPerSubmap, maxLidarRange) builds a local occupancy map from the
%   last nScansPerSubmap scans using their estimated poses from pGraph.

% Map resolution
mapResolution = 10; % cells per meter

% Create a local occupancy map
submap = occupancyMap(2*maxLidarRange, 2*maxLidarRange, mapResolution);
submap.GridLocationInWorld = [-maxLidarRange, -maxLidarRange];

% Get pose of anchor scan (first scan in submap)
anchorIdx = count - nScansPerSubmap + 1;
if anchorIdx < 1
    anchorIdx = 1;
end

nodes = pGraph.nodes;
if size(nodes,1) < anchorIdx
    return;
end

anchorPose2d = nodes(anchorIdx, 1:3); % x, y, theta (from quaternion)

% Insert each scan in the submap
for s = anchorIdx:count
    if s > size(nodes,1)
        break;
    end
    nodePose = nodes(s, 1:3);

    % Relative pose from anchor
    dx    = nodePose(1) - anchorPose2d(1);
    dy    = nodePose(2) - anchorPose2d(2);
    relX  = dx;
    relY  = dy;
    relYaw = nodePose(3) - anchorPose2d(3);

    if s <= length(lidarScans2d) && ~isempty(lidarScans2d{s})
        try
            insertRay(submap, [relX + maxLidarRange, relY + maxLidarRange, relYaw], ...
                lidarScans2d{s}, maxLidarRange);
        catch
            % skip if insert fails
        end
    end
end

end
