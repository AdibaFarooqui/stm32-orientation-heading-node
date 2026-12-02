function live_compass_view(port)
    % LIVE_COMPASS_VIEW Display the board's orientation and heading in real time.
    %
    % First run serialportlist("available") in the MATLAB Command Window.
    % Copy the board's port name into the command below, replacing COM5:
    % live_compass_view("COM5")
    % On macOS, the port name usually starts with /dev/cu.usbmodem.
    %
    % Reads orientation data at 460800 baud and updates a simple board model.
    % Orientation is calculated on the STM32; this viewer does not record data.
    % Close other applications using the port before starting.
    % Close the figure to stop and release the connection.

    % Model is schematic, not dimensional CAD. +Y points away from USB; +Z is up.
    % Magnetic ENU coordinates: X=east, Y=north, Z=up. q=[w x y z] maps body to ENU.
    % Other I/S/B/U records are drained but not plotted. This viewer DOES NOT LOG.

    % A caller supplies the serial-port name; the function creates its own state.
    % All helper functions are defined below in this same file.
    if nargin<1 || strlength(string(port))==0
        disp(serialportlist('available'));
        error('Supply a port, e.g. live_compass_view("/dev/cu.usbmodem11203").');
    end
    if strcmpi(string(port),"selftest"),
        selftest();
        return;
    end

    % Display colours and the existing one-second stale-data threshold.
    navy=[16 43 78]/255;
    blue=[80 141 182]/255;
    pale=[236 243 248]/255;
    warnColour=[.65 .32 .06];
    staleAfter=1.0;

    % The viewer and recorder must use the serial port separately.
    % Cleanup objects release the connection and figure when the function exits.
    s=serialport(port,460800,'Timeout',.5);
    serialCleanup=onCleanup(@()releasePort(s)); %#ok<NASGU>
    flush(s,'input');

    % Build the display window and magnetic/true-north selector.
    f=figure('Name','FP Embedded | Live orientation','NumberTitle','off',...
        'Color','w','Position',[100 100 1100 690]);
    figureCleanup=onCleanup(@()closeFigure(f)); %#ok<NASGU>
    uicontrol(f,'Style','text','Units','normalized','Position',[.035 .92 .7 .055],...
        'String','LIVE EMBEDDED COMPASS','BackgroundColor','w','ForegroundColor',navy,...
        'FontSize',20,'FontWeight','bold','HorizontalAlignment','left');
    reference=uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.76 .925 .20 .045],...
        'String',{'Magnetic north','True north'},'FontSize',12,'BackgroundColor','w');

    % The 3-D axes remain fixed; only the schematic board geometry is rotated.
    ax=axes(f,'Position',[.055 .28 .56 .59]);
    hold(ax,'on');
    axis(ax,'equal');
    axis(ax,[-1.8 1.8 -1.8 1.8 -1.8 1.8]);
    view(ax,35,25);
    grid(ax,'on');
    ax.GridColor=[.8 .85 .9];
    ax.FontSize=11;
    xlabel(ax,'East');
    ylabel(ax,'North');
    zlabel(ax,'Up');
    title(ax,'MCU orientation — magnetic ENU','Color',navy);
    % Fixed horizontal reference plane, clearly separate from the moving model.
    patch(ax,'Vertices',[-1.5 -1.5 -1.45;1.5 -1.5 -1.45;1.5 1.5 -1.45;-1.5 1.5 -1.45],...
        'Faces',[1 2 3 4],'FaceColor',pale,'EdgeColor',[.7 .8 .9]);

    % Construct board, expansion-board and USB shapes locally; no CAD file is loaded.
    [vertices,faces]=boxGeometry(.70,1.15,.06,[0 0 0]);
    body=patch(ax,'Vertices',vertices,'Faces',faces,'FaceColor',navy,'EdgeColor',blue);
    [topVertices,topFaces]=boxGeometry(.49,.55,.08,[0 .35 .15]);
    top=patch(ax,'Vertices',topVertices,'Faces',topFaces,'FaceColor',blue,'EdgeColor','w');
    [usbVertices,usbFaces]=boxGeometry(.22,.20,.09,[0 -1.22 .04]);
    usb=patch(ax,'Vertices',usbVertices,'Faces',usbFaces,'FaceColor',[.65 .7 .75],'EdgeColor',navy);
    arrowVertices=[-.09 -.4 .075;.09 -.4 .075;.09 .1 .075;.25 .1 .075;0 .43 .075;-.25 .1 .075;-.09 .1 .075];
    arrow=patch(ax,'Vertices',arrowVertices,'Faces',1:7,'FaceColor','w','EdgeColor','none');
    usbLabel=text(ax,0,-1.52,0,'USB','HorizontalAlignment','center','Color',navy,'FontWeight','bold');
    forwardLabel=text(ax,0,1.48,.1,'FORWARD (+Y)','HorizontalAlignment','center','Color',blue,'FontWeight','bold');
    modelHandles=[body top usb arrow];
    set(modelHandles,'FaceAlpha',.25);

    % The compass dial displays the selected firmware heading.
    ca=axes(f,'Position',[.69 .43 .26 .40]);
    hold(ca,'on');
    axis(ca,'equal');
    axis(ca,[-1.3 1.3 -1.3 1.3]);
    axis(ca,'off');
    th=linspace(0,2*pi,361);
    plot(ca,sin(th),cos(th),'Color',navy,'LineWidth',1.5);
    for a=0:30:330
        plot(ca,[.90 1]*sind(a),[.90 1]*cosd(a),'Color',blue);
    end
    text(ca,0,1.17,'N','HorizontalAlignment','center','FontSize',15,'FontWeight','bold','Color',navy);
    text(ca,1.17,0,'E','HorizontalAlignment','center','FontSize',13,'Color',navy);
    text(ca,0,-1.17,'S','HorizontalAlignment','center','FontSize',13,'Color',navy);
    text(ca,-1.17,0,'W','HorizontalAlignment','center','FontSize',13,'Color',navy);
    needle=plot(ca,[nan nan],[nan nan],'-','Color',blue,'LineWidth',4);
    headingText=text(ca,0,-.40,'---°','HorizontalAlignment','center','FontSize',20,'FontWeight','bold','Color',navy);
    modeText=text(ca,0,-.68,'Magnetic heading','HorizontalAlignment','center','FontSize',11,'Color',navy);
    angles=uicontrol(f,'Style','text','Units','normalized','Position',[.65 .26 .33 .15],...
        'String','Waiting for orientation','BackgroundColor','w','ForegroundColor',navy,'FontSize',13);
    status=uicontrol(f,'Style','text','Units','normalized','Position',[.035 .14 .93 .085],...
        'String','Waiting for F records. Keep the board stationary until bias is READY.',...
        'BackgroundColor',pale,'ForegroundColor',navy,'FontSize',12,'HorizontalAlignment','left');
    info=uicontrol(f,'Style','text','Units','normalized','Position',[.035 .065 .93 .06],...
        'String','Close this window to stop. Only this viewer may use the serial port.',...
        'BackgroundColor','w','ForegroundColor',navy,'FontSize',10,'HorizontalAlignment','left');
    fprintf('Live view on %s at 460800 baud. Close the window to stop. No recording is saved.\n',port);

    % Keep partial serial lines and the latest accepted orientation record.
    % Host receive age uses a local timer, not the MCU timing clock.
    buf='';
    latest=[];
    lastStamp=nan;
    lastNew=-inf;
    received=0;
    bad=0;
    discarded=0;
    hostClock=tic;
    lastDraw=-inf;

    % Receive and display telemetry until the figure is closed.
    while isgraphics(f)
        now=toc(hostClock);
        n=s.NumBytesAvailable;

        % Existing backlog policy: discard queued bytes rather than replay old poses.
        if n>65536
            flush(s,'input');
            buf='';
            latest=[];
            lastNew=-inf;
            discarded=discarded+1;
            n=0;
        end
        if n>0
            bytes=read(s,n,'uint8');
            buf=[buf char(bytes(:).')]; %#ok<AGROW>

            % Process complete lines and retain any incomplete final line for the next read.
            ends=find(buf==char(10));
            start=1;
            for k=1:numel(ends)
                line=strtrim(buf(start:ends(k)-1));
                start=ends(k)+1;

                % Only F records drive the display; other record types are consumed but ignored.
                if startsWith(line,'F,')
                    row=parseF(line);
                    if isempty(row),
                        bad=bad+1;
                        continue;
                    end
                    received=received+1;

                    % Repeated board timestamps do not refresh the host receive-age indicator.
                    if row(1)~=lastStamp
                        latest=row;
                        lastStamp=row(1);
                        lastNew=toc(hostClock);
                    end
                end
            end
            if ~isempty(ends),
                buf=buf(start:end);
            end
            if numel(buf)>4096,
                buf='';
                bad=bad+1;
            end
        end
        now=toc(hostClock);

        % Limit GUI updates to the existing 0.05-second interval.
        if now-lastDraw>=.05
            lastDraw=now;
            if isempty(latest)
                status.String='WAITING — no current orientation frame. Keep board still; check firmware/port if this persists.';
                status.ForegroundColor=warnColour;
                set(modelHandles,'FaceAlpha',.25);
                set(needle,'XData',[nan nan],'YData',[nan nan]);
                headingText.String='---°';
                angles.String='Waiting for orientation';
            else

                % Decode state/validity fields and convert the transmitted fixed-point values.
                v=latest;
                age=now-lastNew;
                flags=uint32(v(3));
                stale=age>staleAfter;
                validQ=bitand(flags,uint32(1))~=0;
                magnetic=bitand(flags,uint32(2))~=0;
                settled=bitand(flags,uint32(8))~=0;
                q=v(8:11)/1e6;
                qNorm=norm(q);

                % Check quaternion finiteness, norm and estimator state before rotating the model.
                validQ=validQ && all(isfinite(q)) && abs(qNorm-1)<.02 && ...
                    (v(2)==2 || v(2)==3);
                trueMode=reference.Value==2;
                decl=v(22)/1000;
                declOK=abs(decl)<=180;

                % Heading needs the required magnetic/heading flags and a current valid pose.
                headingOK=bitand(flags,uint32(6))==6 && validQ && ~stale;
                if trueMode,
                    headingOK=headingOK && declOK && v(21)>=0 && v(21)<360000;
                end

                % Rotate the existing model vertices using the received MCU quaternion.
                if validQ && ~stale
                    R=qMatrix(q/qNorm);
                    if trueMode && magnetic && declOK,
                        R=declinationRotation(decl)*R;
                    end
                    body.Vertices=(R*vertices')';
                    top.Vertices=(R*topVertices')';
                    usb.Vertices=(R*usbVertices')';
                    arrow.Vertices=(R*arrowVertices')';
                    usbLabel.Position=(R*[0;-1.52;0])';
                    forwardLabel.Position=(R*[0;1.48;.1])';
                    set(modelHandles,'FaceAlpha',1);
                else
                    set(modelHandles,'FaceAlpha',.25);
                end

                % Update the heading readout only when the existing validity checks permit it.
                if headingOK
                    h=v(7)/1000;
                    if trueMode,
                        h=v(21)/1000;
                    end
                    if h<0 || h>=360,
                        headingOK=false;
                    end
                end
                if headingOK
                    set(needle,'XData',[0 .84*sind(h)],'YData',[0 .84*cosd(h)]);
                    headingText.String=sprintf('%.1f°',h);
                else
                    set(needle,'XData',[nan nan],'YData',[nan nan]);
                    headingText.String='---°';
                end
                if trueMode
                    modeText.String='True heading';
                    frame='true ENU';
                else
                    modeText.String='Magnetic heading';
                    frame='magnetic ENU';
                end
                if ~magnetic,
                    frame='6D orientation — north unavailable';
                end
                title(ax,['MCU orientation — ' frame],'Color',navy);
                if validQ && ~stale
                    angles.String=sprintf('Roll: %+.1f°     Pitch: %+.1f°\nDeclination: %+.3f° east\nQuaternion norm: %.6f',...
                        v(5)/1000,v(6)/1000,decl,qNorm);
                else
                    angles.String='Orientation unavailable / stale';
                end

                % Translate the transmitted bias-state number into a display label.
                bias={'SETTLING','COLLECTING','READY','RETRY'};
                bi=v(12)+1;
                biasName='UNKNOWN';
                if bi>=1 && bi<=numel(bias) && bi==floor(bi),
                    biasName=bias{bi};
                end

                % Explain unavailable, initialising and stale outputs in the status panel.
                if stale
                    message='STALE — last pose frozen and faded; no new board timestamp.';
                    col=warnColour;
                elseif ~validQ
                    message='WAITING — orientation is not valid yet; keep board stationary.';
                    col=warnColour;
                elseif ~magnetic
                    message='6D ONLY — tilt available; magnetic heading unavailable.';
                    col=warnColour;
                elseif ~settled
                    message='INITIALISING — magnetic orientation available; initial settling incomplete.';
                    col=warnColour;
                elseif ~headingOK
                    message='HEADING UNAVAILABLE — forward axis may be near vertical.';
                    col=warnColour;
                else
                    message='LIVE — displaying the latest MCU estimate.';
                    col=navy;
                end
                status.String=sprintf('%s\nBias %s | State %d | Valid flags %d | Estimator resets %d',message,biasName,v(2),v(3),v(4));
                status.ForegroundColor=col;
            end
            if isfinite(lastNew),
                ageLabel=sprintf('%.2f s',now-lastNew);
            else,
                ageLabel='n/a';
            end
            info.String=sprintf('F frames: %d | Malformed F: %d | Backlog discards: %d | Host receive age: %s\nSchematic model; no independent accuracy reference. Close window to stop and release port.',...
                received,bad,discarded,ageLabel);
            drawnow;
        end
        pause(.005);
    end
end

% Validate the existing 22-field orientation record without changing its values.
function v=parseF(line)
    v=[];
    if ~startsWith(line,'F,'),
        return;
    end
    x=str2double(strsplit(line(3:end),','));
    if numel(x)~=22 || any(~isfinite(x)) || any(x~=fix(x)),
        return;
    end
    if x(1)<0 || x(1)>2^32-1 || x(2)<0 || x(2)>5 || x(3)<0 || x(3)>15 || x(4)<0,
        return;
    end
    v=x;
end

% Convert scalar-first quaternion components [w x y z] into a rotation matrix.
function R=qMatrix(q)
    w=q(1);
    x=q(2);
    y=q(3);
    z=q(4);
    R=[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y);...
        2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x);...
        2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
end

% Apply the transmitted declination to the display reference frame.
function R=declinationRotation(d)
    % Heading is atan2(east,north), clockwise positive: rotate ENU by -d about Up.
    R=[cosd(d) sind(d) 0;-sind(d) cosd(d) 0;0 0 1];
end

% Return vertices and faces for a schematic rectangular component.
function [v,f]=boxGeometry(x,y,z,c)
    v=[-x -y -z;x -y -z;x y -z;-x y -z;-x -y z;x -y z;x y z;-x y z]+c;
    f=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
end

% Release the port even if execution exits through an error or interruption.
function releasePort(s)
    try,
        delete(s);
    catch,
    end
end

% Avoid attempting to delete a figure that the user has already closed.
function closeFigure(f)
    if isgraphics(f),
        delete(f);
    end
end

% Existing optional checks are retained; normal viewing does not invoke them.
function selftest()
    assert(norm(qMatrix([1 0 0 0])-eye(3),'fro')<1e-12);
    R=qMatrix([cosd(45) 0 0 -sind(45)]);
    e=R*[0;1;0];
    assert(abs(atan2d(e(1),e(2))-90)<1e-10);
    e=declinationRotation(1.252)*e;
    assert(abs(atan2d(e(1),e(2))-91.252)<1e-10);
    R=qMatrix([cosd(15) sind(15) 0 0]);
    e=R*[0;1;0];
    assert(abs(e(3)-.5)<1e-10);
    row=[123456 3 15 0 0 0 0 1000000 0 0 0 2 602 1 0 0 0 0 0 0 1252 1252];
    csv=sprintf('%.0f,',row);
    line=['F,' csv(1:end-1)];
    assert(isequal(parseF(line),row));
    assert(isempty(parseF('F,1,2,3')));
    assert(isempty(parseF(strrep(line,'1000000','NaN'))));
    row(3)=0;
    row(7:11)=intmin('int32');
    csv=sprintf('%.0f,',row);
    assert(~isempty(parseF(['F,' csv(1:end-1)])));
    fprintf('PASS: identity, clockwise yaw, declination sign, tilt, F-field parsing and invalid-orientation sentinel.\n');
end
