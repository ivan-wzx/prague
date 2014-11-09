
clear;
rng('shuffle');
s_size = 300;
t_size = 50;
patchSize = 7;
NORMALIZE = 1;
step = 480 - patchSize + 1;

rgbpath = '/home/ivanwzx/Documents/nyu_20/rgb/';
depthpath = '/home/ivanwzx/Documents/nyu_20/depth/';
labelpath = '/home/ivanwzx/Documents/nyu_20/labels/';

list = [58 7 124 24 136 157 19 88 3 83 5 344 238 13 80 89 408 49 66]; % Lin's list except headboar & refriger
list2 = [26 36 28 169 12 144 158 119 172]; % Berkeley's list

fns = arrayfun(@(x)(x.name),dir([rgbpath,'*.png']),'UniformOutput',false);
s_ind = randperm(length(fns));
s_fns = fns(s_ind(1:s_size));

%% Construct the db
I = imread([rgbpath, s_fns{1}]);
gray = rgb2gray(I);
patches = im2col(gray,[patchSize patchSize]);
single_patch_size = size(patches,2);

patch_db = single(zeros(size(patches,1),single_patch_size*s_size/10));
%label_db = uint16(zeros(size(patches,1),single_patch_size*s_size/10));
current_no = 1;
for i=1:s_size
    disp(num2str(i));
    I = imread([rgbpath, s_fns{i}]);
    gray = rgb2gray(I);
    [Gx, Gy] = imgradientxy(gray);
    [Gmag, Gdir] = imgradient(Gx, Gy);
    % patches = single(im2col(Gmag,[patchSize patchSize]));
    patches = im2colmex(Gmag,patchSize);
    % Embed the label information
    fn = s_fns{i};
    lfn = [fn(1:5) '-label.png'];
    label = imread([labelpath, lfn]);
    for j=1:length(list)
        label(label==list(j)) = 7;
    end
    for j=1:length(list2)
        label(label==list2(j)) = 7;
    end
    label(label~=7) = 0;
    label(label==7) = 1;
    % l_patches = im2col(label,[patchSize patchSize]);
    l_patches = im2colmex(double(label), patchSize);
    patch_size = sum(sum(l_patches)>10 & sum(l_patches)<35);
    if current_no+patch_size > size(patch_db,2)
        error('index exceeds!');
    end
    patch_db(:,current_no:current_no + patch_size-1) = patches(:,sum(l_patches)>10 & sum(l_patches)<35);
    %label_db(:,current_no:current_no + patch_size-1) = l_patches(:,sum(l_patches)>10 & sum(l_patches)<35);
    current_no = current_no + patch_size;
end
patch_db = patch_db(:,1:current_no-1);
%label_db = label_db(:,1:current_no-1);

% Normalize the patch
if (NORMALIZE)
	patch_db_norm = patch_db .* patch_db;
	patch_db_norm = sqrt(sum(patch_db_norm));
	patch_db_norm = patch_db ./ repmat(patch_db_norm, size(patch_db,1),1);
else
	db_std = std(patch_db);
	db_std = 1 ./ db_std;
	db_avg = sum(patch_db) / patchSize / patchSize;
	patch_db_norm = (patch_db - repmat(db_avg,size(patch_db,1),1));
	patch_db_norm = patch_db_norm .* repmat(db_std,size(patch_db,1),1);
end
patch_db_norm = patch_db;

%save('patch_db_norm','patch_db_norm','-v7.3');
%save('patch_db','patch_db','-v7.3');

%% Testing the retrieval
for ti=1:t_size
	testid = randi(length(fns));
	disp(['Testid:' num2str(testid)]);
	I = imread([rgbpath, fns{testid}]);
	gray = rgb2gray(I);
	[Gx, Gy] = imgradientxy(gray);
	[Gmag, Gdir] = imgradient(Gx, Gy);
	t_patches = im2colmex(Gmag, patchSize);
	% normalize the patches
	% t_std = std(t_patches);
	% t_std = 1 ./ t_std;
	% t_avg = sum(t_patches) / patchSize / patchSize;
	% t_patches_norm = (t_patches - repmat(t_avg,size(t_patches,1),1));
	% t_patches_norm = t_patches_norm .* repmat(t_std,size(t_patches,1),1);
	t_patches_norm = t_patches;

	% fn = fns{testid};
	% lfn = [fn(1:5) '-label.png'];
	% label = imread([labelpath, lfn]);
	% t_l_patches = im2col(label,[patchSize patchSize]);

	%%
	ret_i = zeros(ceil(size(t_patches,2)/step), step);
	starti = [1:step:size(t_patches,2)];
	parfor i=1:length(starti)
		disp([num2str(i),'/',num2str(length(starti))]);
		t_end = min(starti(i)+step-1, size(t_patches,2));
		test_sample_norm = t_patches_norm(:,starti(i):t_end);
		[v, ind] = kNNmex(patch_db_norm, test_sample_norm, 10);
		%label_result = label_db(:,ind(1:10));
		ret_i(i,:) = sum(v) / 10;
	end
	ret_i = ret_i';
	save(['score_' fn(1:5)],'ret_i','-v7.3');
end

%% Test on randomly selected patches and visualize
% t_ind = randperm(single_patch_size);
% for i=1:10
%     test_sample = t_patches(:,t_ind(i));
%     test_sample_norm = (test_sample - sum(test_sample)/patchSize/patchSize) / std(test_sample);
%     diff = (patch_db_norm - repmat(test_sample_norm,1,size(patch_db,2))).^2;
%     diff = sqrt(sum(diff));
%     [v,ind] = sort(diff,'ascend');
%     rresult = patch_db(:,ind(1:10));
%     %test_label = t_l_patches(:,t_ind(i));
%     %rresult_label = label_db(:,ind(1:10));
%     subplot(10,10,(i-1)*10+1), imshow(imresize(reshape(test_sample,patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+2), imshow(imresize(reshape(rresult(:,1),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+3), imshow(imresize(reshape(rresult(:,2),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+4), imshow(imresize(reshape(rresult(:,3),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+5), imshow(imresize(reshape(rresult(:,4),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+6), imshow(imresize(reshape(rresult(:,5),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+7), imshow(imresize(reshape(rresult(:,6),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+8), imshow(imresize(reshape(rresult(:,7),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+9), imshow(imresize(reshape(rresult(:,8),patchSize,patchSize),5));
%     subplot(10,10,(i-1)*10+10), imshow(imresize(reshape(rresult(:,9),patchSize,patchSize),5));
% end
