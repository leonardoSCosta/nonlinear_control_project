function [t, v, w, xe, ye, thetae, sigma1, sigma2, px, py] = read_control(path)
%read_control Retorna os dados do controle contidos no arquivo em 'path'
%% Set up the Import Options and import the data
opts = delimitedTextImportOptions("NumVariables", 18);

% Specify range and delimiter
opts.DataLines = [2, Inf];
opts.Delimiter = ",";

% Specify column names and types
opts.VariableNames = ["t", "v", "w", "xe", "ye", "thetae", "sigma1", "sigma2", "p1x", "p1y", "p2x", "p2y", "p3x", "p3y", "p4x", "p4y", "p5x", "p5y"];
opts.VariableTypes = ["double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double", "double"];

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
px = [tbl.p1x, tbl.p2x, tbl.p3x, tbl.p4x, tbl.p5x, tbl.p1x];
py = [tbl.p1y, tbl.p2y, tbl.p3y, tbl.p4y, tbl.p5y, tbl.p1y];

end
