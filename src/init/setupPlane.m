function out = setupPlane()

% prof said "pacco da circa 0.6-0.8 kg, avevo usato k = 100 N/m e c = 2·ζ·m·√(k/m) con ζ ≈ 0.8–1"

plane.k = 100;

xi = 0.9;       % middle value
m = 0.7;
plane.C = 2*xi*0.7*sqrt(plane.k/m);  % middle value

out = plane;

end





