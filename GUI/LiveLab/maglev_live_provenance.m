function records=maglev_live_provenance(root)
files=[dir(fullfile(fileparts(mfilename('fullpath')),'*.m')); ...
    dir(fullfile(root,'GUI','maglev_gui.m')); ...
    dir(fullfile(root,'Experiments','Robustness','*.m')); ...
    dir(fullfile(root,'Experiments','Robustness','*robustness.slx')); ...
    dir(fullfile(root,'Controllers','*','*_final.mat'))];
records=struct('file',{},'sha256',{});
for n=1:numel(files)
    name=fullfile(files(n).folder,files(n).name);fid=fopen(name,'rb');assert(fid~=-1);
    closer=onCleanup(@()fclose(fid));bytes=fread(fid,inf,'*uint8');clear closer;
    digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
    records(n)=struct('file',name,'sha256',lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end
end
