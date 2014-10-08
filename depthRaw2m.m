
function d=depthRaw2m(raw)

% shift-away the last 3-bit
d = bsxfun(@rdivide,raw,8);    

%for i=1:size(raw,1)
%    for j=1:size(raw,2)
%        d(i,j) = bitshift(raw(i,j),-3);
%    end
%end

d = double(d); %/1000; % convert the unit to meter

end