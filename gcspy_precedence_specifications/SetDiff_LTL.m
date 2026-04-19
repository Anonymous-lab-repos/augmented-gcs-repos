% % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % %
%   Method:
%       Returns the complement of union of N = (N_obs + N_lb) sets,
%       X = (X_obs U X_lb), within specified bounding set, D. (D\X). 
%
%   Syntax:
%       [out,G] = SetDiff_LTL(D,Obs,lbSet,level,setType)
%
%   Inputs:
%       D -  Environment bounding set in R^n (Needs to be a convex set).            
%        options : {"Zono" - zono object in R^n defining the bounding set}
%                  {"HRep" - 1 x n vector defining the maximum bounds of  
%                            domain set for each direction in R^n}
%       Obs - n x 2 cell array obstacle A and b matrices.
%       lbSet - n x 2 cell array labeled set A and b matrices.
%       level - {0,1,12,2} for method used to merge neighboring sets.
%
%   Outputs:
%       Z - Output set in R^n (2 x n cell array of labeled and free space
%           A and b matrices) 
%       G - Graph of the free space and labeled sets.
%
%   Notes:
%       Z is technically the closure of the complement of the union of sets
%       in X within the domain D.
%
%       Level 0 - is a hyperplane arrangement with cells contained in X
%       removed. No attempt to reduce the number of sets through merging.
%
%       Level 1 - identifies neighboring sets that can be merged under the 
%       restriction that the neighboring sets can only differ by one
%       hyperplane. An iterative algorithm is used to identify multiple 
%       pairs of sets to be merged at each iteration by solving a linear 
%       program to get a solution to the maximum matching problem.
%
%       Level 2 - identifies additional neighboring sets that can be merged
%       while preserving convexity by solving a linear program for each
%       candidate pair of cells.
%        
%       Level 12 - sequentially executes Level 1 then Level 2.
%
%   Dependency:
%       zonoLAB (https://github.com/ESCL-at-UTD/zonoLAB)
%       Gurobi (https://www.gurobi.com)
%       MPT3 (https://www.mpt3.org/pmwiki.php/Main/Installation)
%
% % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % %
function [out,G] = SetDiff_LTL(D,obs,lbSet,level,options)

arguments
    D
    obs
    lbSet
    level {mustBeMember(level,[0,1,12,2])}  
    options.domainType {mustBeMember(options.domainType,["Zono","HRep"])} 
end

if strcmp(options.domainType,"HRep") 
    D = zono(diag(D)./2, D'./2);
end

N_obs = size(obs,1);
N_lbSet = size(lbSet,1);

obj = [obs;lbSet]; % Concatenate obstacle and labeled set cell arrays

N = size(obj,1); % Number of obstacle and labeled sets
n = size(D.c,1); % Dimension of sets                

[Hd, fd] = zono2HPoly(D);
nHd = size(Hd,1);

% Collect all unique halfspaces
H = [Hd];
f = [fd];
markings{1} = ones(size(H,1),1,'int8');
nH = zeros(N,1);
HiIndx = cell(N,1);
markings = cell(N,1);
tol = 10^-6;

for i = 1:N
    Hi = obj{i,1};
    fi = obj{i,2};
    nH(i) = size(Hi,1);
    HiIndx{i} = zeros(nH(i),1);
    for j = 1:nH(i)
        vecAngles = [H f]*[Hi(j,:) fi(j)]'./(vecnorm([H f]')'*vecnorm([Hi(j,:) fi(j)]'));
        RepeatIndx = find((abs(abs(vecAngles)-1)<=tol)==1,1);
        if isempty(RepeatIndx)
            HiIndx{i}(j) = size(H,1)+1;
            H = [H;Hi(j,:)];
            f = [f;fi(j)];
            markings{i}(j,1) = ones(1,1,'int8');
        else
            HiIndx{i}(j) = RepeatIndx;
            if abs(vecAngles(RepeatIndx)-1)<=tol
                markings{i}(j,1) = ones(1,1,'int8');
            else
                markings{i}(j,1) = -ones(1,1,'int8');
            end
        end
    end
end

% Find maximum value, a, need for bounded ReLU
B = boundingBox(D);
L = max(B.c+B.G*ones(B.nG,1));
a = L*max(sum(abs(H),2)) + max(abs(f)); 
% Compute shallow (1 layer) NN (output layer does not matter)
[NN,~] = reluNN(D,{-H(nHd+1:end,:),zeros(1,size(H,1)-nHd)},{f(nHd+1:end),0},a);

HPA = projection(NN,1:n); % Project onto set dimensions to get hyperplane arrangement

% Identify cells (vectors of binary variables that are non-empty)

leaves = getLeaves(HPA,[]);


% Define marking vector for all regions
Mr = int8([ones(nHd,size(leaves,2));leaves]);
MrIndx = [1:size(Mr,2)];

% Indentify indices of obstacle cells (i.e. sets in obs)
MbIndx = [];
for i = 1:N_obs
    MbIndx = [MbIndx find(sum(Mr(HiIndx{i},:)==markings{i}) == int8(nH(i)))];
end
MbIndx = sort(MbIndx);
MbIndx(diff(MbIndx)==0) = []; % Remove repeats
Mb = Mr(:,MbIndx);
MwIndx = setdiff(round(MrIndx),round(MbIndx));
Mw = Mr(:,MwIndx);

% Indentify indices of Labeled cells (i.e. sets in lbSet)
MlbIndx = [];
Mlb = {};
for i = 1:N_lbSet
    j = i+N_obs;
    Indx = find(sum(Mr(HiIndx{j},:)==markings{j}) == int8(nH(j)));
    MlbIndx = [MlbIndx Indx];
    Mlb = [Mlb Mr(:,Indx)];
end

MlbIndx = sort(MlbIndx);
MlbIndx(diff(MlbIndx)==0) = []; % Remove repeats
MwIndx = setdiff(round(MwIndx),round(MlbIndx));
Mw = Mr(:,MwIndx);



nr = size(Mr,2); % Total number of cells
nw = size(Mw,2); % Number of cells in complement
nb = nr-nw; % Number of cells in obj


if level == 0 % No attempt to combine cells
    
    G = createGCSgraph(Mw,Mlb);
    out = createHRep(Mw,lbSet,H,f);

elseif level == 1 || level == 12  % Proceed to Levels 1 and 2
    maxIter = 100;
    [Mw,G] = updateMarkings(Mw,Mlb,[],maxIter,1,H,f);
    if level == 12 % Additional attempt to merge cells solving LPs
        maxIter = 20;
        [Mw,G] = updateMarkings(Mw,Mlb,G,maxIter,12,H,f);
    end
        out = createHRep(Mw,lbSet,H,f);
else
    maxIter = 20;
    [Mw,G] = updateMarkings(Mw,Mlb,[],maxIter,2,H,f);
    out = createHRep(Mw,lbSet,H,f);
end
end

% Local functions
function [Mw,G] = updateMarkings(Mw,Mlb,G,maxIter,level,H,f)

    if level == 12
        G0 = adjacency(G);
        level = 2;
    else
        G = createGCSgraph(Mw,Mlb);
        G0 = adjacency(G);
    end

    nlb = size(Mlb,2);
    nW = size(Mw,2);
    %A = zeros(nW); % Construct a directed graph with adjacency matrix A
    for iter = 1:maxIter
        nW = size(Mw,2);
        weights = sum(Mw == int8(-1),2); % Constructing a weighted graph seems more effective
        
        C = zeros(nW); % Construct a weighted graph with adjacency matrix C
        for i = 1:nW
            for j = 1:i-1
                if (level == 1) && (nnz(abs(Mw(:,i)-Mw(:,j))>0) == 1) % Add edge if cells differ by 1 hyperplane
                    indx = abs(Mw(:,i)-Mw(:,j))==2;
                    C(i,j) = weights(indx);
                elseif (level == 2) && (nnz(abs(Mw(:,i)-Mw(:,j))==2) == 1)
                    indx = abs(Mw(:,i)-Mw(:,j))==2;
                    C(i,j) = weights(indx);
                end
            end
        end
        C = C+C';
        G = graph(C);
        Inc = incidence(G);
        if level == 2
            [G,Inc] = level2UpdateGraph(Inc,Mw,H,f,C);
        end
        nEdges = size(Inc,2);
        if nEdges == 0
            break
        end
        edgeWeights = G.Edges.Weight;
        % Solve linear program to determine maximum matching
        [edges,~,~] = solveLP(edgeWeights,abs(Inc),ones(nW,1),[],[],zeros(nEdges,1),ones(nEdges,1),[]);
        edges = floor(edges);
        if isempty(edges)
            break
        end
        [rowNeg,~] = ind2sub([size(Inc,1),nnz(edges)],[find(full(Inc(:,edges==1))==-1)]');
        [rowPos,~] = ind2sub([size(Inc,1),nnz(edges)],[find(full(Inc(:,edges==1))==1)]');
        if level == 2
            [Mw] = level2UpdateMw(edges,Mw,rowNeg,rowPos);
        end
        % Update markings to reflect merged cells
        rem = setdiff(1:nW,[rowNeg rowPos]);
        Mw = [(Mw(:,rowNeg)+Mw(:,rowPos))/2 Mw(:,rem)];

        % Update GCS adjacency matrix
        for i = 1:size(rowPos,2) % Remove edges from A
            G0(rowPos(i)+nlb,rowNeg(i)+nlb) = 0;
            G0(rowNeg(i)+nlb,rowPos(i)+nlb) = 0;
        end

        G0 = [G0(:,1:nlb) (G0(:,rowNeg+nlb)+G0(:,rowPos+nlb)) G0(:,rem+nlb)];
        G0 = [G0(1:nlb,:); (G0(rowNeg+nlb,:)+G0(rowPos+nlb,:)); G0(rem+nlb,:)];

        if iter == maxIter
            disp(['Warning: Maximum number of iteration reached at Level ', num2str(level), ' of complement.'])
        end
    end

    % Create GCS Graph
    G = graph(G0);
end

function [G,Inc] = level2UpdateGraph(Inc,Mw,H,f,C)
    [rowNeg,~] = ind2sub(size(Inc),[find(full(Inc)==-1)]');
    [rowPos,~] = ind2sub(size(Inc),[find(full(Inc)==1)]');
    for i = 1:length(rowNeg)
        candidatesIndx = find(abs(sum([Mw(:,rowNeg(i)) Mw(:,rowPos(i))],2)) == 1);
        passFlag = 1;
        for j = 1:length(candidatesIndx)
            if Mw(candidatesIndx(j),rowNeg(i)) == 0
                MTest = Mw(:,rowPos(i));
            else
                MTest = Mw(:,rowNeg(i));
            end
            sign = double(MTest(candidatesIndx(j),:));
            MTest(candidatesIndx(j)) = 0;
            Hi = diag(double(MTest))*H;
            Hi(MTest==0,:) = [];
            fi = diag(double(MTest))*f;
            fi(MTest==0) = [];
            [~,fVal,~] = solveLP(sign*H(candidatesIndx(j),:)',Hi,fi,[],[],-inf(size(Hi,2),1),inf(size(Hi,2),1),[]);
            if fVal <= sign*f(candidatesIndx(j)) % Constraint was not necessary
                passFlag = 1;
            else
                passFlag = 0;
                break
            end
        end
        if passFlag == 0
            C(rowPos(i),rowNeg(i)) = 0;
            C(rowNeg(i),rowPos(i)) = 0;
        end
    end
    C = C+C';
    G = graph(C);
    Inc = incidence(G);
end

function [Mw] = level2UpdateMw(edges,Mw,rowNeg,rowPos)
    indxEdge = find(edges);
    for i = 1:length(indxEdge)
        candidatesIndx = find(abs(sum([Mw(:,rowNeg(i)) Mw(:,rowPos(i))],2)) == 1);
        for j = 1:length(candidatesIndx)
            if Mw(candidatesIndx(j),rowNeg(i)) == 0
                Mw(candidatesIndx(j),rowPos(i)) = 0;
            else
                Mw(candidatesIndx(j),rowNeg(i)) = 0;
            end
        end
    end
end

function out = createHybZono(Mw,D,H,f,Hd,a,n)
    nw = size(Mw,2);
    Mm = double(Mw);
    % Collect as hybrid zonotope
    N = nw;
    nb = ceil(log2(N)); % Number of binary variables required for union
    % Create Lambda hybZono that represents SOS1 constraint for "turning on and
    % off" each of the N sets.
    combos = ff2n(nb);
    combos(combos==0) = -1;
    offset = 1 - sum(combos<=0,2);
    Lambda = hybZono([0.5*eye(N);zeros(nb,N)],[zeros(N,nb);0.5*eye(nb)],[0.5*ones(N,1);0.5*ones(nb,1)],...
        0.5*ones(1,N),zeros(1,nb),1-0.5*N);
    Lambda = halfspaceIntersection(Lambda,[[-eye(N);zeros(2^nb-N,N)] -combos],-offset);
    Lambda = projection(Lambda,1:N);
    MmModa = Mm(1:end-size(Hd,1),:);
    MmModa(MmModa == -1) = 0;
    MmModb = Mm(1:end-size(Hd,1),:);
    MmModb(MmModb == 1) = 0;
    MmModb(MmModb == -1) = 1;
    MmMod = [MmModa;MmModb];
    MmSet = MmMod*Lambda;
    out = cartProd(D,MmSet);
    out = halfspaceIntersection(out,[[H;-H] a*eye(2*size(H,1))],[f;-f]+a*ones(2*size(H,1),1));
    out = projection(out,1:n);
end

function HRep = createHRep(Mw,lbSet,H,f)

    nw = size(Mw,2);
    HRep = cell(2,nw);
    
    for i = 1:nw
        Poly_obj = minHRep(Polyhedron(H.*double(Mw(:,i)),f.*double(Mw(:,i)))); % Compute minHRep of each white cell
        HRep{1,i} = Poly_obj.A; % Store minHRep of each white cell
        HRep{2,i} = Poly_obj.b;
    end

    HRep = [lbSet' HRep];

end

function G = createGCSgraph(Mw,Mlb)

    n_merge = cellfun(@size,Mlb,'UniformOutput',false);
    nlb = cell2mat(n_merge');
    nlb = sum(nlb(:,2));


    nW = size(Mw,2);
    % Construct a directed graph with adjacency matrix A
    A = zeros(nlb + nW);
    Mwlb = [cell2mat(Mlb) Mw]; % Append labeled set markings
    for i = 1:(nlb+nW)
        for j = 1:i-1
            if (nnz(abs(Mwlb(:,i)-Mwlb(:,j))>0) == 1) % Add edge if cells differ by 1 hyperplane
                A(i,j) = 1;
            end
        end
    end
    A = A+A';

    % Merge labeled set cells 

    nlb = size(Mlb,2);

    for i = 1:nlb
        merge = n_merge{i}(2);
        Ah = sum(A(i:(i-1)+merge,setdiff([1:size(A,2)],[i:(i-1)+merge])),1);
        Ah(Ah~=0) = 1;
    
        Av = sum(A(setdiff([1:size(A,2)],[i:(i-1)+merge]),i:(i-1)+merge),2);
        Av(Av~=0) = 1;
        Av = [Av(1:(i-1)); 0; Av(i:end)];
    
        A(i:(i-1)+merge,:) = [];
        A(:,i:(i-1)+merge) = [];
    
        A = [A(1:(i-1),:); Ah; A(i:end,:)];
        A = [A(:,1:(i-1)) Av A(:,i:end)];
    end

    G = graph(A);


end
