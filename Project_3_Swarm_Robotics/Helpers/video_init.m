% A simple script to begin a video
    
    mkdir('Videos');
    vidname = ['Videos\',filename,'.mp4'];
    V=VideoWriter(vidname,'MPEG-4');
    V.FrameRate = 30;
    V.Quality = 100;
    frames = [];


