function fig = logo_fig(varargin)
    % LOGO_FIG 最终微调版：Logo 整体下移，时间戳字体放大并向左挪回空白区
    fig = figure(varargin{:});
    timeStr = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
    
    % 1. Logo 专属坐标轴：Y 起始位从 0.005 降到 0.002（整体往下压一点，离底部更近）
    logoAx = axes('Parent', fig, 'Units', 'normalized', ...
                  'Position', [0.07, 0.002, 0.18, 0.14], ...
                  'Visible', 'off', 'HandleVisibility', 'off');
              
    [toolDir, ~, ~] = fileparts(mfilename('fullpath'));
    logoPath = fullfile(toolDir, 'logo.png');
    
    if exist(logoPath, 'file')
        try
            img = imread(logoPath);
            image(logoAx, img);
            set(logoAx, 'Visible', 'off', 'XTick', [], 'YTick', []);
            axis(logoAx, 'tight'); axis(logoAx, 'off');
        catch
        end
    end
    
    % 2. 时间戳排版：X 往左挪到 0.1，字体大小从 9.5 放大到 15
    annotation(fig, 'textbox', [0.1, 0.001, 0.3, 0.045], ...
               'String', ['Generated: ', timeStr], ...
               'EdgeColor', 'none', 'FontSize', 15, 'FontName', 'Helvetica', ...
               'VerticalAlignment', 'middle', 'HandleVisibility', 'off', ...
               'Color', [0.4, 0.4, 0.4]);
           
    % 3. 主绘图区精细排版（核心平衡调整）：
    % - 左边距从 0.13 缩至 0.12（让左侧纵坐标标签不过分留白）
    % - 底边距从 0.13 保持 0.13（给下方的 Logo 腾出充足的绝对空间）
    % - 宽度从 0.775 收窄至 0.7（让右侧往左收，两边对称）
    % - 高度至 0.7（让图窗更方正）
    axes('Parent', fig, 'Position', [0.12, 0.13, 0.7, 0.7]);
end