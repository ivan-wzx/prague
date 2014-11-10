function masks = getmask(blobs, imgh, imgw)

masks = zeros(imgh, imgw, size(blobs,1));
for i=1:size(blobs,1)
    masks(blobs{i,1}.rect(1):blobs{i,1}.rect(3), blobs{i,1}.rect(2):blobs{i,1}.rect(4), i) = blobs{i,1}.mask;
end

end