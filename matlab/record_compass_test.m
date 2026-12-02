function [I,S,F,B] = record_compass_test(port, durationSeconds)
    % RECORD_COMPASS_TEST Record measurements, orientation and diagnostics.
    %
    % First run serialportlist("available") in the MATLAB Command Window.
    % Replace COM5 below with the board's port name; 60 records for 60 seconds:
    % [I,S,F,B] = record_compass_test("COM5", 60)
    % On macOS, the port name usually starts with /dev/cu.usbmodem.
    % The recording duration defaults to 60 seconds.
    %
    % Reads serial data at 460800 baud and saves the raw log, CSV files and
    % MATLAB data in a timestamped folder under recordings/.
    %
    % Returns tables for sensor events (I), system diagnostics (S),
    % orientation (F) and I2C diagnostics (B).
    % Close the viewer and other applications using the port before starting.

    % Inputs are supplied by the caller; no base-workspace variables are read.
    arguments
        port (1,1) string
        durationSeconds (1,1) double {mustBePositive} = 60
    end

    % Create a timestamped folder beneath the MATLAB current folder.
    folder=fullfile(pwd,"recordings","compass_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
    mkdir(folder);

    % Preserve received bytes before parsing. Cleanup closes the log on exit.
    fid=fopen(fullfile(folder,'serial_raw.txt'),'wb');
    assert(fid>=0,'Cannot open recording file');
    fileCleanup=onCleanup(@() fclose(fid));

    % Connect at the firmware baud rate. Close other clients using this port.
    % Flushing discards bytes already buffered when the connection opens.
    board=serialport(port,460800,'Timeout',1);
    portCleanup=onCleanup(@() delete(board));
    flush(board);

    % Numeric buffers for I (events), S (status), F (orientation) and B (bus).
    % B initially holds status rows; it becomes the returned bus table later.
    A=zeros(ceil(durationSeconds*300)+1000,12);
    B=zeros(ceil(durationSeconds*2)+100,13);
    C=zeros(ceil(durationSeconds*15)+100,22);
    D=zeros(ceil(durationSeconds*2)+100,13);

    % Row counts, parser diagnostics and an incomplete-line buffer.
    ni=0;
    ns=0;
    nf=0;
    nb=0;
    malformed=0;
    other=0;
    bytes=0;
    pending='';
    lastBias=-1;
    fprintf('Recording %.1f seconds. Keep still until bias is READY and orientation initialises.\n',durationSeconds);
    fprintf('Normal capture needs no reset. Firmware IRQ_COMPASS_V4, baud 460800.\n');
    timer=tic;

    % Read available bytes until the requested duration has elapsed.
    while toc(timer)<durationSeconds
        count=board.NumBytesAvailable;
        if count==0,
            pause(0.005);
            continue;
        end
        block=read(board,count,'uint8');
        bytes=bytes+numel(block);
        fwrite(fid,block,'uint8');
        pending=[pending char(block(:).')]; %#ok<AGROW>

        % Parse complete newline-terminated records; keep any trailing fragment.
        cuts=find(pending==char(10));
        start=1;
        for k=1:numel(cuts)
            line=strtrim(pending(start:cuts(k)-1));
            start=cuts(k)+1;
            if numel(line)<2 || line(2)~=',' || ~ismember(line(1),'ISFB')
                other=other+1;
                continue;
            end
            fields=split(string(line),',');
            v=str2double(fields(2:end)).';

            % Match the exact field counts emitted by the compass firmware.
            expected=12;
            if line(1)=='S' || line(1)=='B',
                expected=13;
            elseif line(1)=='F',
                expected=22;
            end
            if numel(v)~=expected || any(~isfinite(v))
                malformed=malformed+1;
                continue;
            end

            % Route each recognised record to its numeric buffer.
            switch line(1)
                case 'I',
                    ni=ni+1;
                    A(ni,:)=v;
                case 'S',
                    ns=ns+1;
                    B(ns,:)=v;
                case 'B',
                    nb=nb+1;
                    D(nb,:)=v;
                case 'F'
                    nf=nf+1;
                    C(nf,:)=v;

                    % Print startup-bias transitions only when the reported state changes.
                    if v(12)~=lastBias
                        names={'SETTLING','COLLECTING','READY','RETRY'};
                        if v(12)>=0 && v(12)<=3
                            fprintf('Gyro bias: %s; attempt %d, accepted samples %d\n',names{v(12)+1},v(14),v(13));
                        end
                        lastBias=v(12);
                    end
            end
        end
        if ~isempty(cuts),
            pending=pending(start:end);
        end
    end

    % Name the recorded fields. Keep these CSV column names for existing analyses.
    I=array2table(A(1:ni,:),'VariableNames',{'seq','source','edge_us','latency_us','work_us','flags','v1','v2','v3','v4','v5','v6'});
    S=array2table(B(1:ns,:),'VariableNames',{'time_us','seq','imu_edges','mag_edges','event_drops','output_drops','i2c_errors','uart_errors','empty_events','pins','sensor_stack_bytes','logger_stack_bytes','late_events'});
    F=array2table(C(1:nf,:),'VariableNames',{'time_us','state','valid','resets','roll_mdeg','pitch_mdeg','heading_mdeg','qw_scaled','qx_scaled','qy_scaled','qz_scaled','bias_state','bias_n','bias_attempt','bias_timeouts','bias_rejected','bias_reason','bx_scaled','by_scaled','bz_scaled','true_heading_mdeg','declination_mdeg'});
    B=array2table(D(1:nb,:),'VariableNames',{'time_us','started','completed','errors','timeouts','start_failures','recoveries','recovery_failures','unexpected_callbacks','backoffs','last_error','state','resync_requests'});
    % INT32_MIN is the explicit invalid-data sentinel, not a physical measurement.
    if nf>0
        angles=C(1:nf,5:7);
        angles(angles==-2147483648)=NaN;
        angles=angles/1000;
        quat=C(1:nf,8:11);
        quat(quat==-2147483648)=NaN;
        quat=quat/1e6;
        F.roll_deg=angles(:,1);
        F.pitch_deg=angles(:,2);
        F.heading_deg=angles(:,3);
        % Backward-compatible magnetic alias.
        F.magnetic_heading_deg=F.heading_deg;
        h=F.true_heading_mdeg;
        h(h==-2147483648)=NaN;
        F.true_heading_deg=h/1000;
        F.declination_deg_east=F.declination_mdeg/1000;
        F.heading_correction_error_deg=mod(F.true_heading_deg-F.magnetic_heading_deg-F.declination_deg_east+180,360)-180;
        F.qw=quat(:,1);
        F.qx=quat(:,2);
        F.qy=quat(:,3);
        F.qz=quat(:,4);
        F.bias_x_dps=F.bx_scaled/1e6;
        F.bias_y_dps=F.by_scaled/1e6;
        F.bias_z_dps=F.bz_scaled/1e6;
        F.quaternion_norm_error=abs(sqrt(sum(quat.^2,2))-1);
    end

    % Save parsed tables and capture metadata; raw bytes were saved during capture.
    writetable(I,fullfile(folder,'irq_events.csv'));
    writetable(S,fullfile(folder,'irq_summary.csv'));
    writetable(F,fullfile(folder,'orientation.csv'));
    writetable(B,fullfile(folder,'i2c_transactions.csv'));
    save(fullfile(folder,'recording.mat'),'I','S','F','B','durationSeconds','bytes','malformed','other','pending');
    fprintf('Bytes: %d; I rows: %d; S rows: %d; F rows: %d; B rows: %d; malformed: %d\n',bytes,ni,ns,nf,nb,malformed);

    % Report sequence boundaries and per-source timing from the received events.
    resetSeen=false;
    if ni>1
        ds=diff(I.seq);
        resetSeen=any(ds<=0);
        fprintf('Reset/sequence boundaries: %d; missing output sequences: %d\n',sum(ds<=0),sum(max(ds-1,0)));
        segment=cumsum([0;ds<=0]);
        for source=1:2

            % Exclude recovery-read rows (flag 64) from these event-interval summaries.
            use=I.source==source & bitand(uint32(I.flags),64)==0;
            t=I.edge_us(use);
            seg=segment(use);
            dt=mod(diff(t),2^32);

            % Exclude intervals across sequence boundaries and intervals outside 0--1 s.
            dt=dt(diff(seg)==0 & dt>0 & dt<1e6);
            if ~isempty(dt),
                fprintf('Source %d rate %.2f Hz; mean/max interval %.2f/%.2f us\n',source,1e6/mean(dt),mean(dt),max(dt));
            end
            if any(use)
                fprintf('Source %d latency max %.0f us; total read+fusion work mean/max %.1f/%.0f us\n',source,max(I.latency_us(use)),mean(I.work_us(use)),max(I.work_us(use)));
            end
        end
        fprintf('Recovery-read rows: %d; read-error rows: %d\n',sum(bitand(uint32(I.flags),64)>0),sum(bitand(uint32(I.flags),32)>0));
        fprintf('Late events excluded from fusion in capture: %d\n',sum(bitand(uint32(I.flags),128)>0));
    end

    % Display final recorded diagnostic counters and orientation state.
    if ns>0,
        disp(S(end,:));
    else,
        warning('No status rows received. Check running firmware and port.');
    end
    if nb>0
        fprintf('Final I2C transaction counters:\n');
        disp(B(end,:));
    else
        warning('No B rows: confirm IRQ_COMPASS_V4 firmware is running.');
    end
    if nf>0
        fprintf('Final bias=%d, orientation state=%d valid=%d resets=%d\n',F.bias_state(end),F.state(end),F.valid(end),F.resets(end));
        err=F.quaternion_norm_error(isfinite(F.quaternion_norm_error));
        if ~isempty(err),
            fprintf('Maximum transmitted-quaternion norm error: %.6g\n',max(err));
        end

        % This checks declination arithmetic, not accuracy against geographic north.
        e=F.heading_correction_error_deg(isfinite(F.heading_correction_error_deg));
        if ~isempty(e),
            fprintf('Maximum heading-correction arithmetic error: %.6f deg\n',max(abs(e)));
        end
        fprintf('Last magnetic/true heading: %.3f / %.3f deg; declination: %+.3f deg east\n',F.magnetic_heading_deg(end),F.true_heading_deg(end),F.declination_deg_east(end));

        % Preserve the existing plotting condition: no event-sequence reset,
        % and every consecutive orientation interval below two seconds.
        if ~resetSeen
            dt=mod(diff(F.time_us),2^32)/1e6;
            if all(dt<2)
                time=[0;cumsum(dt)];
                fig=figure('Name','IRQ orientation stationary check','Color','w');
                tiledlayout(3,1);
                nexttile;
                plot(time,F.roll_deg);
                ylabel('Roll (deg)');
                grid on;
                nexttile;
                plot(time,F.pitch_deg);
                ylabel('Pitch (deg)');
                grid on;
                nexttile;
                plot(time,F.magnetic_heading_deg,time,F.true_heading_deg);
                legend('Magnetic','True');
                ylabel('Heading (deg)');
                xlabel('Capture time (s)');
                grid on;
                savefig(fig,fullfile(folder,'orientation.fig'));
                exportgraphics(fig,fullfile(folder,'orientation.png'),'Resolution',180);
            end
        end
    else
        warning('No F rows received: this recorder requires the IRQ_COMPASS_V4 firmware.');
    end
    fprintf('Saved: %s\n',folder);
end
