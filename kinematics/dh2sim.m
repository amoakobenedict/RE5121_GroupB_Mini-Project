function q_sim = dh2sim(q_dh, geom)
%DH2SIM Convert DH angles (fk.m / ik.m) to Simscape joint angles.
%
%   q_sim = DH2SIM(q_dh, geom)
%   q_dh : 3xN DH joint angles (rad), [waist; shoulder; elbow]
%   geom : from params.m (uses geom.dhSign and geom.dhOffset)
%
%   q_sim = dhSign .* (q_dh - dhOffset). The inverse is sim2dh.m.
%   Speeds and accelerations convert with the sign only:
%       dq_sim = dhSign .* dq_dh,   ddq_sim = dhSign .* ddq_dh

q_sim = geom.dhSign(:) .* (q_dh - geom.dhOffset(:));

end
