function q_dh = sim2dh(q_sim, geom)
%SIM2DH Convert Simscape joint angles to the DH angles used by fk.m / ik.m.
%
%   q_dh = SIM2DH(q_sim, geom)
%   q_sim : 3xN joint angles as Simscape measures them (rad), [waist; shoulder; elbow]
%   geom  : from params.m (uses geom.dhSign and geom.dhOffset)
%
%   q_dh = dhSign .* q_sim + dhOffset. The inverse is dh2sim.m.
%   Works on one column or many columns at once.

q_dh = geom.dhSign(:) .* q_sim + geom.dhOffset(:);

end
