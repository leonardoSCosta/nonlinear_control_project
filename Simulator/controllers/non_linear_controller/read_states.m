function [t, x, y, theta, v, w] = read_states(path)
%read_states Retorna os dados do sensor contidos no arquivo em 'path'
%% Set up the Import Options and import the data
opts = delimitedTextImportOptions("NumVariables", 6);

% Specify range and delimiter
opts.DataLines = [2, Inf];
opts.Delimiter = ",";

% Specify column names and types
opts.VariableNames = ["t", "x", "y", "theta", "v", "w"];
opts.VariableTypes = ["double", "double", "double", "double", "double", "double"];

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


end