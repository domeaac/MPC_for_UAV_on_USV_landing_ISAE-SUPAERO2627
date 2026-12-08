function mesh = bargeMesh(L, W, H, rake, stlFile)
%BARGEMESH  Triangle mesh of a flat, symmetric raft (zattera) in the boat body frame.
%
%   mesh = bargeMesh()                 default 3 x 1.5 x 0.35 m, 0.4 m rake
%   mesh = bargeMesh(L, W, H, rake)
%   mesh = bargeMesh(..., stlFile)     also writes the mesh as an STL file
%                                      (usable with plotTransforms 'MeshFilePath')
%
%   Body frame: x forward, y left, z up. The deck is flat at z = 0 and
%   centred on the origin, so the boat reference point is the centre of the
%   deck. The hull goes down to z = -H; all four sides are raked by 'rake',
%   so the hull is symmetric about both the xz and yz planes.
%
%   The hull is built with L along x and W along y, then rotated by 90 deg
%   about z (the deck normal): in the body frame L ends up along y and W
%   along x.
%
%   mesh.V      [8 x 3] vertices [m]
%   mesh.F      [12 x 3] triangles, outward normals
%   mesh.isDeck [12 x 1] true for the two deck triangles

if nargin < 1 || isempty(L),    L = 3;    end
if nargin < 2 || isempty(W),    W = 1.5;  end
if nargin < 3 || isempty(H),    H = 0.35; end
if nargin < 4 || isempty(rake), rake = 0.4; end
assert(rake >= 0 && rake < min(L, W)/2, 'bargeMesh:rake', 'rake must be in [0, min(L,W)/2).');

xd = L/2;          % deck half length
yd = W/2;          % deck half width
xb = xd - rake;    % bottom half length
yb = yd - rake;    % bottom half width

V = [
    -xd -yd  0     % 1  deck,   -x, -y
     xd -yd  0     % 2  deck,   +x, -y
     xd  yd  0     % 3  deck,   +x, +y
    -xd  yd  0     % 4  deck,   -x, +y
    -xb -yb -H     % 5  bottom, -x, -y
     xb -yb -H     % 6  bottom, +x, -y
     xb  yb -H     % 7  bottom, +x, +y
    -xb  yb -H     % 8  bottom, -x, +y
    ];

mesh.F = [
    1 2 3;  1 3 4      % deck   (+z)
    5 7 6;  5 8 7      % bottom (-z)
    1 5 6;  1 6 2      % side -y, raked
    4 3 7;  4 7 8      % side +y, raked
    2 6 7;  2 7 3      % side +x, raked
    1 4 8;  1 8 5      % side -x, raked
    ];

% 90 deg rotation about the deck normal (z). A proper rotation keeps the
% outward orientation of the faces.
Rz = [0 -1 0;
      1  0 0;
      0  0 1];
mesh.V = V * Rz.';

mesh.isDeck = false(size(mesh.F, 1), 1);
mesh.isDeck(1:2) = true;

if nargin >= 5 && strlength(string(stlFile)) > 0
    stlwrite(triangulation(mesh.F, mesh.V), stlFile);
end
end
