function scan2d = exampleHelperCreate2DScan(ptCloud)
% exampleHelperCreate2DScan Convert 3D point cloud to 2D lidar scan
%   scan2d = exampleHelperCreate2DScan(ptCloud) creates a lidarScan object
%   from a 3D pointCloud by projecting points onto the XY plane.

% Extract XY points from point cloud
pts = ptCloud.Location;

% Remove invalid points
validIdx = all(isfinite(pts), 2);
pts = pts(validIdx, :);

if isempty(pts)
    scan2d = lidarScan(zeros(1,360), linspace(-pi, pi, 360));
    return;
end

% Project to 2D (use only X and Y)
xy = pts(:, 1:2);

% Convert to polar coordinates
angles = atan2(xy(:,2), xy(:,1));
ranges = sqrt(xy(:,1).^2 + xy(:,2).^2);

% Define angular bins
angularResolution = deg2rad(0.5);
angleMin = -pi;
angleMax =  pi;
angleBins = angleMin:angularResolution:angleMax;
numBins   = length(angleBins);

% For each angular bin, keep the minimum range (closest point)
binRanges = inf(1, numBins);
for k = 1:length(angles)
    [~, binIdx] = min(abs(angleBins - angles(k)));
    if ranges(k) < binRanges(binIdx)
        binRanges(binIdx) = ranges(k);
    end
end

% Replace inf with 0 (no return)
binRanges(isinf(binRanges)) = 0;

% Create lidarScan object
scan2d = lidarScan(binRanges, angleBins);
end
