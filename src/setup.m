
run('../vlfeat-0.9.19/toolbox/vl_setup.m')

db_dir = 'rgbd-scenes-v2/imgs/scene_01';
fns = arrayfun(@(x)(x.name), dir([db_dir, '/*.png']), 'UniformOutput', false);

depthfile='frame_1188_d.png';
rgbfile='frame_1188.jpg';