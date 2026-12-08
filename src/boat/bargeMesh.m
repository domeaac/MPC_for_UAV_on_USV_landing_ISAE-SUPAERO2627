function mesh = bargeMesh(L, W, H, rake, stlFile)
%BARGEMESH  Triangle mesh of a flat barge (chiatta) in the boat body frame.
%
%   mesh = bargeMesh()                 default 3 x 1.5 x 0.35 m, 0.4 m rake
%   mesh = bargeMesh(L, W, H, rake)
%   mesh = bargeMesh(..., stlFile)     also writes the mesh as an STL file
%                                      (usable with plotTransforms 'MeshFilePath')
%
%   Body frame: x forward (bow), y left, z up. The deck is flat at z = 0 and
%   centred on the origin, so the boat reference point is the centre of the
%   deck. The hull goes down to z = -H; bow and stern are raked, i.e. the
%   bottom is shorter than the deck by 'rake' at each end.
%
%   mesh.V      [8 x 3] vertices [m]
%   mesh.F      [12 x 3] triangles, outward normals
%   mesh.isDeck [12 x 1] true for the two deck triangles

if nargin < 1 || isempty(L),    L = 3;    end
if nargin < 2 || isempty(W),    W = 1.5;  end
if nargin < 3 || isempty(H),    H = 0.35; end
if nargin < 4 || isempty(rake), rake = 0.4; end
assert(rake >= 0 && rake < L/2, 'bargeMesh:rake', 'rake must be in [0, L/2).');

xd = L/2;          % deck half length
xb = L/2 - rake;   % bottom half length
y  = W/2;

mesh.V = [
    -xd -y  0      % 1  deck, stern, right
     xd -y  0      % 2  deck, bow,   right
     xd  y  0      % 3  deck, bow,   left
    -xd  y  0      % 4  deck, stern, left
    -xb -y -H      % 5  bottom, stern, right
     xb -y -H      % 6  bottom, bow,   right
     xb  y -H      % 7  bottom, bow,   left
    -xb  y -H      % 8  bottom, stern, left
    ];

mesh.F = [
    1 2 3;  1 3 4      % deck   (+z)
    5 7 6;  5 8 7      % bottom (-z)
    1 5 6;  1 6 2      % right side (-y)
    4 3 7;  4 7 8      % left side  (+y)
    2 6 7;  2 7 3      % bow, raked   (+x)
    1 4 8;  1 8 5      % stern, raked (-x)
    ];

mesh.isDeck = false(size(mesh.F, 1), 1);
mesh.isDeck(1:2) = true;

if nargin >= 5 && strlength(string(stlFile)) > 0
    stlwrite(triangulation(mesh.F, mesh.V), stlFile);
end
end
