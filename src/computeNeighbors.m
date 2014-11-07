function mesh = computeNeighbors(pcloud, k)
% Compute the normal for each point in the structured input point cloud,
% using the nearest k points

if ~exist('k','var') k=10; end
[neighbors, normals] = computeNeighborsMex(pcloud(:,:,1), pcloud(:,:,2), pcloud(:,:,3), k);

% flatten the point cloud image to array
x = pcloud(:,:,1);
y = pcloud(:,:,2);
z = pcloud(:,:,3);
[w,h] = size(x);
x = x(:);
y = y(:);
z = z(:);
pcloud = zeros(3, w*h);
pcloud(1,:) = x';
pcloud(2,:) = y';
pcloud(3,:) = z';

quiver3(pcloud(1,:),pcloud(2,:),pcloud(3,:),normals(1,:),normals(2,:),normals(3,:)); % visualize the normal
mesh.neighbors = neighbors;
mesh.n = normals;

%     normals = zeros(3, vn);
%     for i = 1: vn
%         nbs = neighbors{i};
%         if (size(nbs,2)==1 && nbs(1) == 0 && nbs(2) == 0)
%             normals(:,i) = [0;0;0];
%             continue;
%         end
%         if (size(nbs,2)<4)
%             normals(:,i) = [0;0;0];
%             continue;
%         end
%         nbs = nbs(1,:) + (nbs(2,:) - 1) * w;
%         pts = pcloud(:,nbs);
%         pts = bsxfun(@minus, pts, mean(pts, 2));
%         coeff = pca(pts');
%         normals(:, i) = coeff(:, end);
%         if dot(normals(:, i), -pcloud(:, i)) < 0  % assume the viewpoint is always (0,0,0)
%             normals(:, i) = -normals(:, i);
%         end
%     end
%     mesh.n = normals;

end