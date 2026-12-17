function [qEnc, qdEnc] = encoderStep(qTrue, countsPerTurn, Ts, tauFilt)
%ENCODERSTEP One sample of the joint encoder model.
%
%   [qEnc, qdEnc] = ENCODERSTEP(qTrue, countsPerTurn, Ts, tauFilt)
%   qTrue         : 3x1 true joint angle (rad), sampled every call
%   countsPerTurn : counts per turn (4096 for this arm)
%   Ts            : sample time (s), 1/1000 for the 1 kHz encoder
%   tauFilt       : time constant of the speed filter (s)
%
%   qEnc is qTrue rounded to the nearest encoder count. qdEnc is a
%   backward difference of qEnc, Ts apart, through a first-order
%   low-pass filter - a plain difference on its own would amplify the
%   +-half-count quantization noise on every sample, this smooths it
%   out at the cost of a bit of lag.
%
%   Call this once per sample, in order - it keeps the last angle and
%   the last filtered speed between calls (persistent). Call
%   resetEncoder() first to start a fresh run.

persistent qPrev qdPrev isFirst
if isempty(isFirst)
    isFirst = true;
    qPrev  = zeros(3,1);   % fixed size (3 joints), not size()-dependent -
    qdPrev = zeros(3,1);   % MATLAB Function blocks need persistents this way
end

resolution = 2*pi / countsPerTurn;
qEnc = round(qTrue(:) / resolution) * resolution;

if isFirst
    qPrev = qEnc;
    isFirst = false;
end

rawDiff = (qEnc - qPrev) / Ts;
alpha   = Ts / (tauFilt + Ts);     % discrete first-order low-pass coefficient
qdEnc   = qdPrev + alpha * (rawDiff - qdPrev);

qPrev  = qEnc;
qdPrev = qdEnc;

end
