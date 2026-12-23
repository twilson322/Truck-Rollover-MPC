function p = withLoadHeight(p, height_m)
%WITHLOADHEIGHT The combination with its trailer's sprung mass centered at height_m above the road.
p.combination.sprungCgHeight_m(2) = height_m;
end
