% % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % %
%   Cell Enumeration:
%       Returns the cell enumeration vectors mj \in {-1,+1}^nh for n_bar feasible
%       cells as a solution of feasibility mixed-integer linear program (MILP)
%   Syntax:
%       [leaves,H,f] = enumerateCells(D,obs)
%   Inputs:
%       D - nd x 2 cell array domain A and b matrices.
%       Obs - n x 2 cell array obstacle A and b matrices.
%   Outputs:
%       leaves - nh x n_bar matrix of cell enumeration.
%       H - nh x n
%       f - nh x 1
%       Hyperplane representation - Hx <= f
% % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % % %

function [leaves,H,f] = enumerateCells(D,obs)


% MILP Setup
N = size(obs,2); % Size of obstacle cell
n = D{1}.Dim; % Full dimension of Domain and obstacles

Hd = D{1}.A; 
fd = D{1}.b;

% Collect all unique halfspaces
H = [obs{1}.A];
f = [obs{1}.b];
nH = zeros(N,1);
tol = 10^-6;

for i = 1:N
    Hi = obs{i}.A;
    fi = obs{i}.b;
    nH(i) = size(Hi,1);
    for j = 1:nH(i)
        vecAngles = [H f]*[Hi(j,:) fi(j)]'./(vecnorm([H f]')'*vecnorm([Hi(j,:) fi(j)]'));
        RepeatIndx = find((abs(abs(vecAngles)-1)<=tol)==1,1);
        if isempty(RepeatIndx)
            H = [H;Hi(j,:)];
            f = [f;fi(j)];
        end
    end
end


% MILP Formulation

M = 10e6; % Arbitrarily large value of M

% Get up to 2^nGb solutions
optSolver = solverOptions;
optSolver.milpSolver = 'gurobi';
optSolver.nSolutions = 2^(n+(size(f,1)+size(fd,1))); % Upper bound on maximum feasible solutions
optSolver.MIPFocus = 0; % Find all feasible solutions

% Problem data for mixed-integer linear program (MILP)
Ab = [H diag(M*ones(size(f,1),1)); -H diag(-M*ones(size(f,1),1)); Hd zeros(size(fd,1),size(f,1))];
b = [f+M; -f; fd];
lb = [-inf*ones(n,1); zeros(size(f,1),1)];
ub = [inf*ones(n,1); ones(size(f,1),1)];
vType(1:n) = 'C'; % Define continues variables
vType(n+1:size(f,1)+n) = 'B'; % Define binary variables
[x,~,~] = solveMILP([],Ab,b,[],[],lb,ub,vType,optSolver);


leaves = [ones(size(fd,1),size(x,2)); x(n+1:end,:)];
leaves = (leaves-0.5)/0.5; % Transform binaries from {0,1} to {-1,1}

% Concatenate all hyperplanes
H = [Hd;H]; 
f = [fd;f];

end

% Local Function


function [x,fVal,exitFlag] = solveMILP(f,A,b,Aeq,beq,lb,ub,vType,optSolver)

if isempty(optSolver)
    optSolver = solverOptions;
end
% Formulated as maximization problem

if ~isempty([A b]) && isempty([Aeq beq])
    model.sense = '<';
    model.A = sparse(A);
    model.rhs = b;
elseif isempty([A b]) && ~isempty([Aeq beq])
    model.sense = '=';
    model.A = sparse(Aeq);
    model.rhs = beq;
elseif isempty([A b]) && isempty([Aeq beq])
    model.sense = '=';
    model.A = sparse(zeros(0,length(lb)));
    model.rhs = [];
else
    error('Can only use < or = constraints (not both) when using gurobi.')
end
if ~isempty(f)
    model.obj = f;
end
model.lb = lb;
model.ub = ub;
model.vtype = vType;
model.modelsense = 'max';
params.Threads = 1;
params.outputflag = 0;
if optSolver.nSolutions > 1
    params.PoolSearchMode = 2;
    params.PoolSolutions = min(optSolver.nSolutions,2e9);
end
params.MIPFocus = optSolver.MIPFocus;
result = gurobi(model,params);
if optSolver.nSolutions == 1
    x = result.x;
    fVal = result.objval;
else
    if ~isfield(result,'pool')
    	x = NaN;
        fVal = NaN;
        exitFlag = -2;
    	return
    end

    x = [result.pool.xn];
    fVal = [result.pool.objval];
end
exitFlag = result.status;




end
