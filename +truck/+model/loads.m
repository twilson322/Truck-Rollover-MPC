function [wheelLoad, transfer, axleForce, ltr] = loads(slip, rollAngle, rollRate, q, p)
%LOADS Wheel loads, lateral load transfer and axle lateral forces for axle slip angles slip ([front, rear]).
%   Each axle's transfer satisfies a moment balance about its ground line:
%   track * transfer = kRoll*phi + cRoll*phiDot + rollCenterHeight*Fy + unsprungMass*ay*(unsprungHeight - rollCenterHeight),
%   where transfer is the load added to the right wheels and removed from the left ones. The balance and the
%   tire forces depend on each other, so they are iterated, starting from the suspension moment alone.
%   wheelLoad is 2-by-2 with rows [left; right] and columns [front, rear]. ltr is the unit's load transfer
%   ratio from the unclamped transfer, so |ltr| = 1 when every inner wheel has lifted.
suspension = q.rollStiffness * rollAngle + q.rollDamping * rollRate;
transfer = suspension / q.track;
for pass = 1:3
    wheelLoad = [q.wheelLoad - transfer; q.wheelLoad + transfer];
    axleForce = sum(truck.model.tireForce([slip; slip], max(wheelLoad, 0), [q.wheelLoad; q.wheelLoad], p), 1);
    lateralAcceleration = sum(axleForce) / q.mass;
    transfer = (suspension + q.rollCenterHeight .* axleForce ...
        + q.unsprungMass * lateralAcceleration .* (q.unsprungHeight - q.rollCenterHeight)) / q.track;
end
wheelLoad = max([q.wheelLoad - transfer; q.wheelLoad + transfer], 0);
ltr = 2 * sum(transfer) / sum(q.axleLoad);
end
