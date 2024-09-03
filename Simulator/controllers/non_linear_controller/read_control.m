function [t, v, w, xe, ye, thetae, sigma1, sigma2] = read_control(path)
%read_control Retorna os dados do controle contidos no arquivo em 'path'
%% Set up the Import Options and import the data
opts = delimitedTextImportOptions("NumVariables", 8);

% Specify range and delimiter
opts.DataLines = [2, Inf];
opts.Delimiter = ",";

% Specify column names and types
opts.VariableNames = ["t", "v", "w", "xe", "ye", "thetae", "sigma1", "sigma2"];
opts.VariableTypes = ["double", "double", "double", "double", "double", "double", "double", "double"];

% Specify file level properties
opts.ExtraColumnsRule = "ignore";
opts.EmptyLineRule = "read";

% Import the data
tbl = readtable(path, opts);

%% Convert to output type
t = tbl.t;
v = tbl.v;
w = tbl.w;
xe = tbl.xe;
ye = tbl.ye;
thetae = tbl.thetae;
sigma1 = tbl.sigma1;
sigma2 = tbl.sigma2;

end
