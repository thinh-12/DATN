function setMode(ax, lbl, modeName)

ax.UserData.mode = modeName;

switch modeName
    case 'start'
        modeText = 'điểm bắt đầu';
    case 'end'
        modeText = 'điểm kết thúc';
    otherwise
        modeText = modeName;
end

lbl.Text = ['Trạng thái: Bấm trên bản đồ để chọn ', modeText];

end
