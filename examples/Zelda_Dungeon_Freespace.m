clear; clc;

%% Room Domain Definitions
Room_Width = 14;
Room_Height = 9;
n = 2;


Room = zono([Room_Width/2 0 ; 0 Room_Height/2], [Room_Width/2; Room_Height/2]);


%% Obstacle/Labeled Set Inventory

% Walls

Wall_s = [0 0; 14 0; 0 1; 14 1];
Wall_n = [0 8; 14 8; 0 9; 14 9];
Wall_e = [13 1; 14 1; 13 8; 14 8];
Wall_w = [0 1; 1 1; 0 8; 1 8];

Wall_sw = [0 0; 6 0; 0 1; 6 1];
Wall_se = [8 0; 14 0; 8 1; 14 1];
Wall_nw = [0 8; 6 8; 0 9; 6 9];
Wall_ne = [8 8; 14 8; 8 9; 14 9];

Wall_ws = [0 1; 1 1; 0 4; 1 4];
Wall_wn = [0 5; 1 5; 0 8; 1 8];
Wall_es = [13 1; 14 1; 13 4; 14 4];
Wall_en = [13 5; 14 5; 13 8; 14 8];

% Obstacle Blocks

Obs_blk = cell(12, 7);

for i = 1:12
    for j = 1:7
        Obs_blk{i,j} = [1 7; 2 7; 1 8; 2 8] + [i-1 1-j; i-1 1-j; i-1 1-j; i-1 1-j];
    end
end

% Doors

Door_s = [6 0; 8 0; 6 1; 8 1];
Door_n = [6 8; 8 8; 6 9; 8 9];
Door_w = [0 4; 1 4; 0 5; 1 5];
Door_e = [13 4; 14 4; 13 5; 14 5];


%% Room 1 Data

clear O L Obs Lbs

n_obs = 20; n_lbs = 4;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_sw;
Obs_Vertices{2} = Wall_se;
Obs_Vertices{3} = Wall_nw;
Obs_Vertices{4} = Wall_ne;

Obs_Vertices{5} = Wall_ws;
Obs_Vertices{6} = Wall_es;
Obs_Vertices{7} = Wall_wn;
Obs_Vertices{8} = Wall_en;

Obs_Vertices{9} = Obs_blk{2,2};
Obs_Vertices{10} = Obs_blk{5,2};
Obs_Vertices{11} = Obs_blk{8,2};
Obs_Vertices{12} = Obs_blk{11,2};
Obs_Vertices{13} = Obs_blk{2,4};
Obs_Vertices{14} = Obs_blk{5,4};
Obs_Vertices{15} = Obs_blk{8,4};
Obs_Vertices{16} = Obs_blk{11,4};
Obs_Vertices{17} = Obs_blk{2,6};
Obs_Vertices{18} = Obs_blk{5,6};
Obs_Vertices{19} = Obs_blk{8,6};
Obs_Vertices{20} = Obs_blk{11,6};


%Labeled Sets
Lbs_Vertices{1} = Door_s; %South Door Entryway
Lbs_Vertices{2} = Door_n; %North Door Entryway
Lbs_Vertices{3} = Door_w; %West Door Entryway
Lbs_Vertices{4} = Door_e; %East Door Entryway

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 2 Data

clear O L Obs Lbs

n_obs = 5; n_lbs = 2;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_n;
Obs_Vertices{2} = Wall_s;
Obs_Vertices{3} = Wall_w;
Obs_Vertices{4} = Wall_en;
Obs_Vertices{5} = Wall_es;


%Labeled Sets
Lbs_Vertices{1} = Door_e;
Lbs_Vertices{2} = Obs_blk{9,7}; 

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)


%% Room 3 Data

clear O L Obs Lbs

n_obs = 17; n_lbs = 1;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_n;
Obs_Vertices{2} = Wall_s;
Obs_Vertices{3} = Wall_e;
Obs_Vertices{4} = Wall_wn;
Obs_Vertices{5} = Wall_ws;

Obs_Vertices{6} = Obs_blk{3,3};
Obs_Vertices{7} = Obs_blk{4,3};
Obs_Vertices{8} = Obs_blk{3,4};
Obs_Vertices{9} = Obs_blk{4,4};
Obs_Vertices{10} = Obs_blk{3,5};
Obs_Vertices{11} = Obs_blk{4,5};

Obs_Vertices{12} = Obs_blk{9,3};
Obs_Vertices{13} = Obs_blk{10,3};
Obs_Vertices{14} = Obs_blk{9,4};
Obs_Vertices{15} = Obs_blk{10,4};
Obs_Vertices{16} = Obs_blk{9,5};
Obs_Vertices{17} = Obs_blk{10,5};

%Labeled Sets
Lbs_Vertices{1} = Door_w;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)


%% Room 4 Data

clear O L Obs Lbs

n_obs = 12; n_lbs = 2;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_ne;
Obs_Vertices{2} = Wall_nw;
Obs_Vertices{3} = Wall_se;
Obs_Vertices{4} = Wall_sw;
Obs_Vertices{5} = Wall_e;
Obs_Vertices{6} = Wall_w;

Obs_Vertices{7} = Obs_blk{6,3};
Obs_Vertices{8} = Obs_blk{7,3};
Obs_Vertices{9} = Obs_blk{6,4};
Obs_Vertices{10} = Obs_blk{7,4};
Obs_Vertices{11} = Obs_blk{6,5};
Obs_Vertices{12} = Obs_blk{7,5};

%Labeled Sets
Lbs_Vertices{1} = Door_s;
Lbs_Vertices{2} = Door_n;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 5 Data

clear O L Obs Lbs

n_obs = 12; n_lbs = 5;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_sw;
Obs_Vertices{2} = Wall_se;
Obs_Vertices{3} = Wall_nw;
Obs_Vertices{4} = Wall_ne;

Obs_Vertices{5} = Wall_ws;
Obs_Vertices{6} = Wall_es;
Obs_Vertices{7} = Wall_wn;
Obs_Vertices{8} = Wall_en;

Obs_Vertices{9} = Obs_blk{3,3};
Obs_Vertices{10} = Obs_blk{10,3};
Obs_Vertices{11} = Obs_blk{3,5};
Obs_Vertices{12} = Obs_blk{10,5};

%Labeled Sets
Lbs_Vertices{1} = Door_s;
Lbs_Vertices{2} = Door_n;
Lbs_Vertices{3} = Door_e;
Lbs_Vertices{4} = Door_w;
Lbs_Vertices{5} = Obs_blk{7,2};

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 6 Data

clear O L Obs Lbs

n_obs = 10; n_lbs = 2;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_nw;
Obs_Vertices{2} = Wall_ne;
Obs_Vertices{3} = Wall_ws;
Obs_Vertices{4} = Wall_wn;
Obs_Vertices{5} = Wall_e;
Obs_Vertices{6} = Wall_s;

Obs_Vertices{7} = Obs_blk{3,2};
Obs_Vertices{8} = Obs_blk{10,2};
Obs_Vertices{9} = Obs_blk{3,6};
Obs_Vertices{10} = Obs_blk{10,6};

%Labeled Sets
Lbs_Vertices{1} = Door_n;
Lbs_Vertices{2} = Door_w;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 7 Data

clear O L Obs Lbs

n_obs = 12; n_lbs = 2;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_nw;
Obs_Vertices{2} = Wall_ne;
Obs_Vertices{3} = Wall_es;
Obs_Vertices{4} = Wall_en;
Obs_Vertices{5} = Wall_w;
Obs_Vertices{6} = Wall_s;

Obs_Vertices{7} = Obs_blk{6,3};
Obs_Vertices{8} = Obs_blk{7,3};
Obs_Vertices{9} = Obs_blk{6,4};
Obs_Vertices{10} = Obs_blk{7,4};
Obs_Vertices{11} = Obs_blk{6,5};
Obs_Vertices{12} = Obs_blk{7,5};

%Labeled Sets
Lbs_Vertices{1} = Door_e;
Lbs_Vertices{2} = Door_n;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 8 Data

clear O L Obs Lbs

n_obs = 8; n_lbs = 3;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_n;
Obs_Vertices{2} = Wall_en;
Obs_Vertices{3} = Wall_es;
Obs_Vertices{4} = Wall_wn;
Obs_Vertices{5} = Wall_ws;
Obs_Vertices{6} = Wall_se;
Obs_Vertices{7} = Wall_sw;

Obs_Vertices{8} = Obs_blk{6,4};

%Labeled Sets
Lbs_Vertices{1} = Door_e;
Lbs_Vertices{2} = Door_s;
Lbs_Vertices{3} = Door_w;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 9 Data

clear O L Obs Lbs

n_obs = 5; n_lbs = 1;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_n;
Obs_Vertices{2} = Wall_s;
Obs_Vertices{3} = Wall_w;
Obs_Vertices{4} = Wall_en;
Obs_Vertices{5} = Wall_es;

%Labeled Sets
Lbs_Vertices{1} = Door_e;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 10 Data

clear O L Obs Lbs

n_obs = 18; n_lbs = 4;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_sw;
Obs_Vertices{2} = Wall_se;
Obs_Vertices{3} = Wall_nw;
Obs_Vertices{4} = Wall_ne;

Obs_Vertices{5} = Wall_ws;
Obs_Vertices{6} = Wall_es;
Obs_Vertices{7} = Wall_wn;
Obs_Vertices{8} = Wall_en;

Obs_Vertices{9} = Obs_blk{2,2};
Obs_Vertices{10} = Obs_blk{3,2};
Obs_Vertices{11} = Obs_blk{9,2};
Obs_Vertices{12} = Obs_blk{10,2};
Obs_Vertices{13} = Obs_blk{2,6};
Obs_Vertices{14} = Obs_blk{3,6};
Obs_Vertices{15} = Obs_blk{9,6};
Obs_Vertices{16} = Obs_blk{10,6};
Obs_Vertices{17} = Obs_blk{6,4};
Obs_Vertices{18} = Obs_blk{7,4};

%Labeled Sets
Lbs_Vertices{1} = Door_s;
Lbs_Vertices{2} = Door_n;
Lbs_Vertices{3} = Door_e;
Lbs_Vertices{4} = Door_w;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 11 Data

clear O L Obs Lbs

n_obs = 52; n_lbs = 2;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_sw;
Obs_Vertices{2} = Wall_se;
Obs_Vertices{3} = Wall_nw;
Obs_Vertices{4} = Wall_ne;
Obs_Vertices{5} = Wall_w;
Obs_Vertices{6} = Wall_e;


Obs_Vertices{7} = Obs_blk{1,3};
Obs_Vertices{8} = Obs_blk{1,2};
Obs_Vertices{9} = Obs_blk{1,1};
Obs_Vertices{10} = Obs_blk{2,1};
Obs_Vertices{11} = Obs_blk{3,1};
Obs_Vertices{12} = Obs_blk{4,1};
Obs_Vertices{13} = Obs_blk{5,1};
Obs_Vertices{14} = Obs_blk{5,2};
Obs_Vertices{15} = Obs_blk{5,3};
Obs_Vertices{16} = Obs_blk{5,4};
Obs_Vertices{17} = Obs_blk{5,5};
Obs_Vertices{18} = Obs_blk{6,5};

Obs_Vertices{19} = Obs_blk{1,5};
Obs_Vertices{20} = Obs_blk{1,6};
Obs_Vertices{21} = Obs_blk{1,7};
Obs_Vertices{22} = Obs_blk{2,7};
Obs_Vertices{23} = Obs_blk{3,7};
Obs_Vertices{24} = Obs_blk{4,7};
Obs_Vertices{25} = Obs_blk{5,7};
Obs_Vertices{26} = Obs_blk{3,6};
Obs_Vertices{27} = Obs_blk{3,5};
Obs_Vertices{28} = Obs_blk{3,4};
Obs_Vertices{29} = Obs_blk{3,3};

Obs_Vertices{30} = Obs_blk{7,3};
Obs_Vertices{31} = Obs_blk{8,3};
Obs_Vertices{32} = Obs_blk{8,4};
Obs_Vertices{33} = Obs_blk{8,5};
Obs_Vertices{34} = Obs_blk{8,6};
Obs_Vertices{35} = Obs_blk{8,7};
Obs_Vertices{36} = Obs_blk{9,7};
Obs_Vertices{37} = Obs_blk{10,7};
Obs_Vertices{38} = Obs_blk{11,7};
Obs_Vertices{39} = Obs_blk{12,7};
Obs_Vertices{40} = Obs_blk{12,6};
Obs_Vertices{41} = Obs_blk{12,5};

Obs_Vertices{42} = Obs_blk{8,1};
Obs_Vertices{43} = Obs_blk{9,1};
Obs_Vertices{44} = Obs_blk{10,1};
Obs_Vertices{45} = Obs_blk{11,1};
Obs_Vertices{46} = Obs_blk{12,1};
Obs_Vertices{47} = Obs_blk{12,2};
Obs_Vertices{48} = Obs_blk{12,3};
Obs_Vertices{49} = Obs_blk{10,2};
Obs_Vertices{50} = Obs_blk{10,3};
Obs_Vertices{51} = Obs_blk{10,4};
Obs_Vertices{52} = Obs_blk{10,5};

%Labeled Sets
Lbs_Vertices{1} = Door_s;
Lbs_Vertices{2} = Door_n;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 12 Data

clear O L Obs Lbs

n_obs = 30; n_lbs = 3;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_sw;
Obs_Vertices{2} = Wall_se;
Obs_Vertices{3} = Wall_ws;
Obs_Vertices{4} = Wall_wn;
Obs_Vertices{5} = Wall_n;
Obs_Vertices{6} = Wall_e;

Obs_Vertices{7} = Obs_blk{4,4};
Obs_Vertices{8} = Obs_blk{5,4};
Obs_Vertices{9} = Obs_blk{6,4};
Obs_Vertices{10} = Obs_blk{7,4};
Obs_Vertices{11} = Obs_blk{8,4};
Obs_Vertices{12} = Obs_blk{9,4};

Obs_Vertices{13} = Obs_blk{4,2};
Obs_Vertices{14} = Obs_blk{3,2};
Obs_Vertices{15} = Obs_blk{2,2};
Obs_Vertices{16} = Obs_blk{2,3};
Obs_Vertices{17} = Obs_blk{2,4};
Obs_Vertices{18} = Obs_blk{2,5};
Obs_Vertices{19} = Obs_blk{2,6};
Obs_Vertices{20} = Obs_blk{3,6};
Obs_Vertices{21} = Obs_blk{4,6};

Obs_Vertices{22} = Obs_blk{9,2};
Obs_Vertices{23} = Obs_blk{10,2};
Obs_Vertices{24} = Obs_blk{11,2};
Obs_Vertices{25} = Obs_blk{11,3};
Obs_Vertices{26} = Obs_blk{11,4};
Obs_Vertices{27} = Obs_blk{11,5};
Obs_Vertices{28} = Obs_blk{11,6};
Obs_Vertices{29} = Obs_blk{10,6};
Obs_Vertices{30} = Obs_blk{9,6};

%Labeled Sets
Lbs_Vertices{1} = Door_s;
Lbs_Vertices{2} = Door_w;
Lbs_Vertices{3} = Obs_blk{7,2};

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)


%% Room 13 Data

clear O L Obs Lbs

n_obs = 14; n_lbs = 1;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_s;
Obs_Vertices{2} = Wall_es;
Obs_Vertices{3} = Wall_en;
Obs_Vertices{4} = Wall_n;
Obs_Vertices{5} = Wall_w;

Obs_Vertices{6} = Obs_blk{7,2};
Obs_Vertices{7} = Obs_blk{6,3};
Obs_Vertices{8} = Obs_blk{8,3};
Obs_Vertices{9} = Obs_blk{5,4};
Obs_Vertices{10} = Obs_blk{7,4};
Obs_Vertices{11} = Obs_blk{9,4};
Obs_Vertices{12} = Obs_blk{6,5};
Obs_Vertices{13} = Obs_blk{8,5};
Obs_Vertices{14} = Obs_blk{7,6};


%Labeled Sets
Lbs_Vertices{1} = Door_e;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 14 Data

clear O L Obs Lbs

n_obs = 11; n_lbs = 3;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_n;
Obs_Vertices{2} = Wall_es;
Obs_Vertices{3} = Wall_en;
Obs_Vertices{4} = Wall_ws;
Obs_Vertices{5} = Wall_wn;
Obs_Vertices{6} = Wall_se;
Obs_Vertices{7} = Wall_sw;

Obs_Vertices{8} = Obs_blk{3,3};
Obs_Vertices{9} = Obs_blk{10,3};
Obs_Vertices{10} = Obs_blk{3,5};
Obs_Vertices{11} = Obs_blk{10,5};



%Labeled Sets
Lbs_Vertices{1} = Door_e;
Lbs_Vertices{2} = Door_w;
Lbs_Vertices{3} = Door_s;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 15 Data

clear O L Obs Lbs

n_obs = 24; n_lbs = 3;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_ne;
Obs_Vertices{2} = Wall_nw;
Obs_Vertices{3} = Wall_wn;
Obs_Vertices{4} = Wall_ws;
Obs_Vertices{5} = Wall_e;
Obs_Vertices{6} = Wall_s;


Obs_Vertices{7} = Obs_blk{2,2};
Obs_Vertices{8} = Obs_blk{4,2};
Obs_Vertices{9} = Obs_blk{6,2};
Obs_Vertices{10} = Obs_blk{7,2};
Obs_Vertices{11} = Obs_blk{9,2};
Obs_Vertices{12} = Obs_blk{11,2};

Obs_Vertices{13} = Obs_blk{2,4};
Obs_Vertices{14} = Obs_blk{4,4};
Obs_Vertices{15} = Obs_blk{6,4};
Obs_Vertices{16} = Obs_blk{7,4};
Obs_Vertices{17} = Obs_blk{9,4};
Obs_Vertices{18} = Obs_blk{11,4};

Obs_Vertices{19} = Obs_blk{2,6};
Obs_Vertices{20} = Obs_blk{4,6};
Obs_Vertices{21} = Obs_blk{6,6};
Obs_Vertices{22} = Obs_blk{7,6};
Obs_Vertices{23} = Obs_blk{9,6};
Obs_Vertices{24} = Obs_blk{11,6};


%Labeled Sets
Lbs_Vertices{1} = Door_n;
Lbs_Vertices{2} = Door_w;
Lbs_Vertices{3} = Obs_blk{9,7};

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 16 Data

clear O L Obs Lbs

n_obs = 26; n_lbs = 2;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_n;
Obs_Vertices{2} = Wall_se;
Obs_Vertices{3} = Wall_sw;
Obs_Vertices{4} = Wall_en;
Obs_Vertices{5} = Wall_es;
Obs_Vertices{6} = Wall_w;


Obs_Vertices{7} = Obs_blk{8,1};
Obs_Vertices{8} = Obs_blk{9,1};
Obs_Vertices{9} = Obs_blk{10,1};
Obs_Vertices{10} = Obs_blk{11,1};
Obs_Vertices{11} = Obs_blk{12,1};
Obs_Vertices{12} = Obs_blk{10,2};
Obs_Vertices{13} = Obs_blk{11,2};
Obs_Vertices{14} = Obs_blk{12,2};
Obs_Vertices{15} = Obs_blk{11,3};
Obs_Vertices{16} = Obs_blk{12,3};

Obs_Vertices{17} = Obs_blk{8,7};
Obs_Vertices{18} = Obs_blk{9,7};
Obs_Vertices{19} = Obs_blk{10,7};
Obs_Vertices{20} = Obs_blk{11,7};
Obs_Vertices{21} = Obs_blk{12,7};
Obs_Vertices{22} = Obs_blk{10,6};
Obs_Vertices{23} = Obs_blk{11,6};
Obs_Vertices{24} = Obs_blk{12,6};
Obs_Vertices{25} = Obs_blk{11,5};
Obs_Vertices{26} = Obs_blk{12,5};



%Labeled Sets
Lbs_Vertices{1} = Door_s;
Lbs_Vertices{2} = Door_e;

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)

%% Room 17 Data

clear O L Obs Lbs

n_obs = 29; n_lbs = 2;
Obs = cell(n_obs, 2); Lbs = cell(n_lbs, 2);
figure; plot(Room, 'k', 0); grid on; axis equal;


%Obstacle Sets
Obs_Vertices{1} = Wall_n;
Obs_Vertices{2} = Wall_s;
Obs_Vertices{3} = Wall_e;
Obs_Vertices{4} = Wall_wn;
Obs_Vertices{5} = Wall_ws;



Obs_Vertices{6} = Obs_blk{2,2};
Obs_Vertices{7} = Obs_blk{3,2};
Obs_Vertices{8} = Obs_blk{4,2};
Obs_Vertices{9} = Obs_blk{5,2};
Obs_Vertices{10} = Obs_blk{6,2};
Obs_Vertices{11} = Obs_blk{7,2};
Obs_Vertices{12} = Obs_blk{8,2};
Obs_Vertices{13} = Obs_blk{9,2};
Obs_Vertices{14} = Obs_blk{10,2};
Obs_Vertices{15} = Obs_blk{11,2};

Obs_Vertices{16} = Obs_blk{2,3};
Obs_Vertices{17} = Obs_blk{2,4};
Obs_Vertices{18} = Obs_blk{2,5};
Obs_Vertices{19} = Obs_blk{2,6};

Obs_Vertices{20} = Obs_blk{11,3};
Obs_Vertices{21} = Obs_blk{11,4};
Obs_Vertices{22} = Obs_blk{11,5};
Obs_Vertices{23} = Obs_blk{11,6};

Obs_Vertices{24} = Obs_blk{3,6};
Obs_Vertices{25} = Obs_blk{4,6};
Obs_Vertices{26} = Obs_blk{5,6};

Obs_Vertices{27} = Obs_blk{10,6};
Obs_Vertices{28} = Obs_blk{9,6};
Obs_Vertices{29} = Obs_blk{8,6};


%Labeled Sets
Lbs_Vertices{1} = Door_w;
Lbs_Vertices{2} = Obs_blk{6,4}+[0 -1; 1 -1; 0 0; 1 0];

hold on; 
for i = 1:n_obs
    O = Polyhedron('V', Obs_Vertices{i});
    O.plot('Alpha', 0.7, 'color', 'black');
    Obs{i,1} = O.A; Obs{i,2} = O.b;
end

for i = 1:n_lbs
    L = Polyhedron('V', Lbs_Vertices{i});
    L.plot('Alpha', 0.5, 'color', 'white');
    Lbs{i,1} = L.A; Lbs{i,2} = L.b;
end

axis off

% Free Space

tic
[out_LTL, G_LTL] = SetDiff_LTL(Room, Obs, Lbs, 2,"domainType","Zono");
toc

plotLTL(out_LTL,G_LTL,Lbs,Obs)


%% Local Functions

function plotLTL(out_LTL,G_LTL,Lbs,Obs)

figure; hold on; grid on;
for i = 1:size(out_LTL,2)
    if i <= size(Lbs,1)
        S = Polyhedron(out_LTL{1,i}, out_LTL{2,i});
        S.plot('Alpha', 0.2, 'color', 'white');
        center = chebyCenter(S);
        text(center.x(1),center.x(2),string(i))
    else
        S = Polyhedron(out_LTL{1,i}, out_LTL{2,i});
        S.plot('Alpha', 0.2, 'color', 'lightblue');
        center = chebyCenter(S);
        text(center.x(1),center.x(2),string(i))
    end
end

for i = 1:size(Obs,1)
    O = Polyhedron(Obs{i,1},Obs{i,2});
    O.plot('Alpha', 0.7, 'color', 'black');
end

axis equal;
axis off

figure;
h = G_LTL.plot;
highlight(h,1:size(Lbs,1),'NodeColor','r',MarkerSize=8);

end
