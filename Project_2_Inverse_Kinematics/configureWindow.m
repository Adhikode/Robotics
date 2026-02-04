function configureWindow()
    % Configure Camera
    set3DView([2, 2, 2], [0, 0, 0.5]);
    
    % Set window aspect ratio
    daspect([1,1,1]);
    
    % Set window limits
    xlim([-1.25, 1.25]);
    ylim([-1.25, 1.25]);
    zlim([0, 1.25]);
    
    % Other parameters
    figsize = [4,4,1.25*30,1.25*22*.75];
    set(gcf, 'Color', 'white','Units','centimeters','Position',figsize)
    lightangle(gca,45,30)
    
    % Force draw
    drawnow limitrate;
    grid on
end

