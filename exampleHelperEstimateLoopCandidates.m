function [loopSubmapIds, scores] = exampleHelperEstimateLoopCandidates(pGraph, ...
    count, submaps, currentScan2d, nScansPerSubmap, ...
    loopClosureSearchRadius, loopClosureThreshold, subMapThresh)
% exampleHelperEstimateLoopCandidates Find submaps that are close to current pose
%   [loopSubmapIds, scores] = exampleHelperEstimateLoopCandidates(...)
%   returns indices of submaps that are spatially close to the current scan
%   and have a good scan match score.

loopSubmapIds = [];
scores = [];

if isempty(pGraph.nodes) || count < 2
    return;
end

% Current robot position from pose graph
nodes = pGraph.nodes;
if count > size(nodes,1)
    currentPos = nodes(end, 1:3);
else
    currentPos = nodes(count, 1:3);
end

currentXY = currentPos(1:2);

% Number of complete submaps (excluding recent ones)
numCompleteSubmaps = floor(count / nScansPerSubmap);

if numCompleteSubmaps <= subMapThresh
    return;
end

% Search submaps excluding the most recent subMapThresh submaps
searchEnd = numCompleteSubmaps - subMapThresh;
if searchEnd < 1
    return;
end

for s = 1:searchEnd
    if s > length(submaps) || isempty(submaps{s})
        continue;
    end

    % Get position of anchor scan of this submap
    anchorScanIdx = (s-1)*nScansPerSubmap + 1;
    if anchorScanIdx > size(nodes,1)
        continue;
    end

    submapPos = nodes(anchorScanIdx, 1:2);

    % Check spatial proximity
    dist = norm(currentXY - submapPos);
    if dist < loopClosureSearchRadius
        % Score using scan matching on 2D submap
        try
            score = scoreSubmap(submaps{s}, currentScan2d, loopClosureThreshold);
            if score > loopClosureThreshold
                loopSubmapIds(end+1) = s; %#ok<AGROW>
                scores(end+1)        = score; %#ok<AGROW>
            end
        catch
            % If scoring fails, add based on proximity alone
            loopSubmapIds(end+1) = s; %#ok<AGROW>
            scores(end+1)        = 0; %#ok<AGROW>
        end
    end
end

end

%--------------------------------------------------------------------------
function score = scoreSubmap(submap, scan2d, threshold)
% Simple scan-to-map scoring using occupancy values along scan rays
score = 0;
if isempty(scan2d) || isempty(submap)
    return;
end

ranges  = scan2d.Ranges;
angles  = scan2d.Angles;
validIdx = ranges > 0 & isfinite(ranges);

if sum(validIdx) == 0
    return;
end

ranges = ranges(validIdx);
angles = angles(validIdx);

% Map center
cx = submap.XWorldLimits(1) + diff(submap.XWorldLimits)/2;
cy = submap.YWorldLimits(1) + diff(submap.YWorldLimits)/2;

% Endpoint positions
px = cx + ranges .* cos(angles);
py = cy + ranges .* sin(angles);

% Sample occupancy at endpoints
hitCount = 0;
for k = 1:length(px)
    val = getOccupancy(submap, [px(k), py(k)]);
    if val > 0.5
        hitCount = hitCount + 1;
    end
end

score = (hitCount / length(px)) * 200; % scale to comparable range
end
