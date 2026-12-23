function [wheelLoad, transfer, axleForce, ltr] = loads(slip, rollAngle, rollRate, properties, ...
    parameters)
%LOADS Wheel loads, lateral load transfer and axle lateral forces for axle slip angles slip ([front,
%   rear]). Each axle's transfer satisfies a moment balance about its ground line: track * transfer
%   = kRoll*phi + cRoll*phiDot + rollCenterHeight*Fy + unsprungMass*ay*(unsprungHeight -
%   rollCenterHeight), where transfer is the load added to the right wheels and removed from the
%   left ones. The balance and the tire forces depend on each other, so they are iterated, starting
%   from the suspension moment alone. wheelLoad is 2-by-2 with rows [left; right] and columns
%   [front, rear]. ltr is the unit's load transfer ratio from the unclamped transfer, so |ltr| = 1
%   when every inner wheel has lifted.
suspension = properties.rollStiffness * rollAngle + properties.rollDamping * rollRate;
transfer = suspension / properties.track;
for pass = 1:3
    wheelLoad = [properties.wheelLoad - transfer; properties.wheelLoad + transfer];
    axleForce = sum(truck.model.tireForce([slip;
        slip], max(wheelLoad, 0), [properties.wheelLoad;
        properties.wheelLoad], parameters), 1);
    lateralAcceleration = sum(axleForce) / properties.mass;
    transfer = (suspension + properties.rollCenterHeight .* axleForce ...
        + properties.unsprungMass * lateralAcceleration .* ...
            (properties.unsprungHeight - properties.rollCenterHeight)) / properties.track;
end
wheelLoad = max([properties.wheelLoad - transfer; properties.wheelLoad + transfer], 0);
ltr = 2 * sum(transfer) / sum(properties.axleLoad);
end
