function [t, v, w] = read_sensor(path)
%read_sensor Retorna os dados do sensor contidos no arquivo em 'path'
%% Set up the Import Options and import the data
opts = delimitedTextImportOptions("NumVariables", 3);

% Specify range and delimiter
opts.DataLines = [2, Inf];
opts.Delimiter = ",";

% Specify column names and types
opts.VariableNames = ["t", "v", "w"];
opts.VariableTypes = ["double", "double", "double"];

% Specify file level properties
opts.ExtraColumnsRule = "ignore";
opts.EmptyLineRule = "read";

% Import the data
tbl = readtable(path, opts);

%% Convert to output type
t = tbl.t;
v = tbl.v;
w = tbl.w;
end