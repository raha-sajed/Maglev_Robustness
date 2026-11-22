function session=maglev_live_reproduce(result_file,root)
% Recompute one completed recorded experiment; this is not animation replay.
% Refuse changed source files or partial runs. Create a NEW output directory.
if nargin<2,root=fileparts(fileparts(fileparts(mfilename('fullpath'))));end
saved=load(result_file,'metadata','events');
assert(strcmp(saved.metadata.status,'completed'),'Reproduction helper requires a completed run.');
addpath(fullfile(root,'Experiments','Robustness'));
files=saved.metadata.provenance;
for n=1:numel(files)
    fid=fopen(files(n).file,'rb');assert(fid~=-1,'Missing source: %s',files(n).file);
    closer=onCleanup(@()fclose(fid));bytes=fread(fid,inf,'*uint8');clear closer;
    digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
    hash=reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]);
    assert(strcmpi(hash,files(n).sha256),'Source changed: %s',files(n).file);
end
settings=saved.metadata.settings;settings.output_parent='';settings.pace=false;
session=MaglevLiveSession(root,settings);
assert(isequaln(session.Noise,saved.metadata.noise),'Noise sequence/settings changed.');
next=1;session.OnSample=@inject;session.run();
assert(next==height(saved.events)+1,'Not all recorded pulse requests were reproduced.');
    function inject(s)
        if next<=height(saved.events) && s.Data(end,1)>=saved.events.request_sim_s(next)-1e-10
            assert(s.requestPulse(),'Recorded pulse could not be scheduled.');
            assert(abs(s.Events(end,2)-saved.events.scheduled_start_s(next))<1e-10);
            next=next+1;
        end
    end
end
