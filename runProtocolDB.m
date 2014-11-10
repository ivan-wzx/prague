
function [curve] = runProtocolDB(mask_path, gt_path, overlap, PROP_LIMIT)
% mask_path - the root dir storing all folders for all the proposals
% gt_path - the dir folder storing all of the ground truth mask files
%
% Assume that all proposal masks for one image is stored in one folder
% under the mask_path, and the first five character of the name of the
% folder is the image number.
%
% You may need to modify mask_ext variable according to the file format of
% the proposals.

if ~exist('PROP_LIMIT','var')
    PROP_LIMIT = 2000;
end
if ~exist('overlap', 'var')
    overlap = 0.6;
end
mask_ext = '*.png'; % modify the extension of the mask-files accordingly

mask_fd = dir(mask_path);
for i=1:length(mask_fd)
    if strcmp(mask_fd(i).name, '.') || strcmp(mask_fd(i).name, '..')
        continue;
    end
    if (~mask_fd(i).isdir)
        continue;
    end
    
    % load in the gt masks
    fn_prec = [mask_fd(i).name(1:5) '*']; 
    gt_fns = arrayfun(@(x)(x.name), dir(fullfile(gt_path, fn_prec)), 'UniformOutput', false);
    gt = cell(length(gt_fns),1);
    gt_no = length(gt_fns);
    for j=1:gt_no
        gt{j} = imread(fullfile(gt_path, gt_fns{j}));
    end
    
    % evaluate the protocol
    fns = arrayfun(@(x)(x.name), dir(fullfile(mask_path, mask_fd(i).name, mask_ext)), 'UniformOutput', false);
    hit_flag = zeros(gt_no,1); % flag indicating whether a gt mask is already hitted
    hit_total = zeros(1, PROP_LIMIT);
    hit = 0;
    for j=1:min(length(fns), PROP_LIMIT)
        mask = imread(fullfile(mask_path, mask_fd(i).name, fns{j}));
        mask(mask~=0) = 1;
        mask = logical(mask);
        % compare to all the gt masks
        for k=1:gt_no
            if hit_flag(k)~=0
                continue;
            end
            union = mask | gt{k};
            union(union~=0) = 1;
            inters = mask & gt{k};
            inters(inters~=0) = 1;
            if sum(union(:)) == 0
                continue;
            end
            Jac = single(sum(inters(:))) / single(sum(union(:)));
            if Jac >= overlap
                hit = hit + 1;
                hit_flag(k) = 1;
            end
        end
        hit_total(j) = hit;
    end
    if length(fns) < PROP_LIMIT  % if acutal proposal no. less than predefined maximum proposal no.
        hit_total(length(fns):end) = hit_total(length(fns));
    end
    hit_all(i,1:PROP_LIMIT) = hit_total / double(gt_no);
    
end

curve = hit_all;

end