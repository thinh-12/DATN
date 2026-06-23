function drones = GetDroneFleet(H)

fixedXYZ = [
    50   50   10
    100  200  10
    200  100  10
    400  400  10
    500  800  10
    1000 520  10
    500  200  10
];

drones = zeros(size(fixedXYZ));
for i = 1:size(fixedXYZ, 1)
    x = max(1, min(size(H, 2), round(fixedXYZ(i, 1))));
    y = max(1, min(size(H, 1), round(fixedXYZ(i, 2))));
    drones(i, :) = [x y fixedXYZ(i, 3)];
end

end
