function [values,valid,reason,stats]=alignPerformanceSignal(channel,grid)
%ALIGNPERFORMANCESIGNAL Apply coverage-aware native-to-analysis alignment.
t=channel.t_s(:); grid=grid(:); kind=channel.kind;
data=channel.values;
if kind=="rotation", data=reshape(data,9,[]).'; end
[uniqueT,~,group]=unique(t,'stable');
clean=nan(numel(uniqueT),size(data,2));
ordered=isfield(channel.provenance,'orderedDuplicates') && channel.provenance.orderedDuplicates;
conflicts=0;
first=[1;find(diff(group)~=0)+1];
last=[first(2:end)-1;numel(group)];
for k=1:numel(uniqueT)
    x=data(first(k):last(k),:);
    if size(x,1)==1 || isequaln(x,repmat(x(1,:),size(x,1),1)) || (kind=="discrete" && ordered)
        clean(k,:)=x(end,:);
    else
        conflicts=conflicts+1;
    end
end
finite=all(isfinite(clean),2);
badRotations=0;
if kind=="rotation"
    for i=find(finite).'
        r=reshape(clean(i,:),3,3);
        if norm(r.'*r-eye(3),'fro')>=1e-6 || abs(det(r)-1)>=1e-6
            finite(i)=false; badRotations=badRotations+1;
        end
    end
end
if isfield(channel.provenance,'maxGap_s')
    maxGap=channel.provenance.maxGap_s;
    assert(isscalar(maxGap) && isfinite(maxGap) && maxGap>0,'PerformanceAlignment:Gap','Expected a positive maximum gap.');
    policy="explicit";
elseif numel(uniqueT)>=2
    maxGap=3*median(diff(uniqueT)); policy="three times observed median interval";
else
    maxGap=0; policy="single observed sample";
end
values=nan(numel(grid),size(data,2));
[exact,ind]=ismember(grid,uniqueT);
exact(exact)=finite(ind(exact));
values(exact,:)=clean(ind(exact),:);
ambiguous=0;
if numel(uniqueT)>1
    bracket=discretize(grid,uniqueT);
    query=find(isfinite(bracket)&~ismember(grid,uniqueT));
    lower=bracket(query); upper=lower+1;
    gap=uniqueT(upper)-uniqueT(lower);
    accepted=finite(lower)&gap<=maxGap+1e-12;
    if kind~="discrete", accepted=accepted&finite(upper); end
    query=query(accepted); lower=lower(accepted); upper=upper(accepted); gap=gap(accepted);
    u=(grid(query)-uniqueT(lower))./gap;
    if kind=="discrete"
        values(query,:)=clean(lower,:);
    elseif kind=="rotation"
        for k=1:numel(query)
            try
                result=pe.interpolateRotation(reshape(clean(lower(k),:),3,3),reshape(clean(upper(k),:),3,3),u(k));
                values(query(k),:)=result(:).';
            catch failure
                if ~strcmp(failure.identifier,'pe:AmbiguousRotation'), rethrow(failure); end
                ambiguous=ambiguous+1;
            end
        end
    else
        values(query,:)=clean(lower,:)+(clean(upper,:)-clean(lower,:)).*u;
    end
end
valid=all(isfinite(values),2);
if kind=="rotation", values=reshape(values.',3,3,[]); end
reason="";
if any(~valid), reason="Outside valid coverage, a gap, or an invalid native sample"; end
stats=struct('conflictingDuplicates',conflicts,'invalidRotations',badRotations,'ambiguousRotations',ambiguous, ...
    'maxGap_s',maxGap,'gapPolicy',policy);
end
