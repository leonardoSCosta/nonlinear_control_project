function [t, x, y, theta, v, w, px, py] = read_states_traj(path)
%read_states_traj Retorna os dados do sensor contidos no arquivo em 'path'
%% Set up the Import Options and import the data
opts = delimitedTextImportOptions("NumVariables", 16);

% Specify range and delimiter
opts.DataLines = [2, Inf];
opts.Delimiter = ",";

% Specify column names and types
opts.VariableNames = ["t", "x", "y", "theta", "v", "w", "p1x", "p1y", "p2x", "p2y", "p3x", "p3y", "p4x", "p4y", "p5x", "p5y"];
opts.VariableTypes = ["double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double"];

% Specify file level properties
opts.ExtraColumnsRule = "ignore";
opts.EmptyLineRule = "read";

% Import the data
tbl = readtable(path, opts);

%% Convert to output type
t = tbl.t;
x = tbl.x;
y = tbl.y;
theta = tbl.theta;
v = tbl.v;
w = tbl.w;
px = [tbl.p1x, tbl.p2x, tbl.p3x, tbl.p4x, tbl.p5x, tbl.p1x];
py = [tbl.p1y, tbl.p2y, tbl.p3y, tbl.p4y, tbl.p5y, tbl.p1y];


end
