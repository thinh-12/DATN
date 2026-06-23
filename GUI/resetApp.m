function resetApp(ax, lbl)

cla(ax);

ax.UserData.mode = '';
ax.UserData.uav = [];
ax.UserData.start = [];
ax.UserData.end = [];
ax.UserData.map = [];
ax.UserData.H = [];
ax.UserData.path = [];
ax.UserData.threats = [];
ax.UserData.collision_margin = 1;
ax.UserData.danger_margin = 20;
ax.UserData.hUAV = [];
ax.UserData.hStart = [];
ax.UserData.hEnd = [];
ax.UserData.hPath = [];
ax.UserData.hAnim = [];
ax.UserData.hNoFlyZones = [];
ax.UserData.hBuildings = [];
ax.UserData.isRunning = false;

title(ax, 'Ban do va quy dao UAV');
xlabel(ax, 'Truc X');
ylabel(ax, 'Truc Y');
zlabel(ax, 'Do cao Z');
grid(ax, 'on');
view(ax, 3);

lbl.Text = 'Trang thai: Da lam moi';

end
