function output= Construct_Parameters_(Model) 
        
    %% Construct parameters
    % % syms t x xdot;

    q= Model.q;
    Q= Model.Q;
    q0= Model.q0;
    qdot= Model.qdot;
    Qdot= Model.Qdot;
    vel= Model.vel;
    veldot= Model.veldot;
    Vel= Model.Vel;
    Veldot= Model.Veldot;
    x = Model.x;
    xdot = Model.xdot;
    X = Model.X;
    Xdot = Model.Xdot;
   
    nVariables = length(Model.q);
    neq = length(Model.Constraints);
    ngdl= length(Model.Drivers);
    NumberOfConstraints=neq; 
    
    fileparameters = fopen(sprintf('Parameters_%s.m', Model.Name), 'w');
    
    fprintf(fileparameters, 'function Param = Parameters_%s(t,x)\n\n', Model.Name);
    fprintf(fileparameters, '%s \n', 'global neq ngdl neqBG'); 
     
    fprintf(fileparameters, '%s \n', '%% Model Parameters'); 
    
    Values= Model.Values;
    Model_Parameters= Model.Parameters;
    % % if NumberOfConstraints
    % %     J = jacobian(constraint, q);
    % %     Constraint=subs(constraint, q, Q);
    % % 
    % %     for i=1:nVariables
    % %         J = subs(J, q(i), Q(i));
    % %         J = subs(J, qdot(i), Qdot(i));
    % %         fprintf('.');
    % %     end
    % % else
    % %     NumberOfConstraints=0; 
    % % end  
    for i=1:size(x,1)
       % % % VectorofVariablesdot(i,1)= str2sym(sprintf('xdot(%.0f)',i));
       % % % VectorofVariables(i,1)= str2sym(sprintf('x(%.0f)',i));
       VectorofVariablesdot{i,1}= sprintf('xdot(%.0f)',i);
       VectorofVariables{i,1}= sprintf('x(%.0f)',i);
       xstr{i,1} = sprintf('%s',x(i));
       xdotstr{i,1} = sprintf('%s',xdot(i));
       xstrsym{i,1} = str2sym(xstr{i,1});
       xdotstrsym{i,1} = str2sym(xdotstr{i,1});
    end
    for i=1:length(Values)
        try
            Valuessym{i}=str2sym(Values{i});
            % % newparameterx=subs(Valuessym{i},x,xstrsym);
            % % newparameterdot=subs(newparameterx,xdot,xdotstrsym)
            % % % Values{i}=replace(sprintf('%s',newparameterdot), '==', '=');
            % % % Values{i}=replace(sprintf('%s',newparameterdot), '==', '=');
            % % Valuessplit{i}=split(Values{i});
            % % Valuessplit=split(Values{i})
            Valuessplit=str2sym(Values{i});
            % % sss=symvar(Valuessplit)
            % % ppp=argnames(Valuessplit)
            % newparameterx=replace(Values{i},xstr,VectorofVariables);
            % newparameterx=replace(newparameterx,xdotstr,VectorofVariablesdot)
            % Values{i}=sprintf('%s',newparameterx);
            newparameterxsym=subs(Valuessplit,x,X);
            newparameterxsym=subs(newparameterxsym,xdot,Xdot);
            % % % Values{i}=sprintf('%s',newparameterx);
            newvalue = replace(sprintf('%s',newparameterxsym),'==','=');
        catch
            newvalue = Values{i};
        end
        for j=1:size(x,1)
           newvalue = replace(newvalue,sprintf('%s',X(j,1)),sprintf('x(%.0f)',j));
        end
        Values{i} = newvalue;


        fprintf(fileparameters, '    %s; \n', Values{i});
    end
    fprintf(fileparameters, '\n');
    
    for i=1:length(Model_Parameters)
        if sum(contains(Values, string(Model_Parameters(i))))
            fprintf(fileparameters, '    Param.%s = %s; \n', Model_Parameters(i), Model_Parameters(i));
            fprintf('.');
        end
    end

    fprintf(fileparameters, ' \nend \n\n');
    fclose(fileparameters);
    
    fprintf('\nConstructed %s \n', sprintf('Parameters_%s.m', Model.Name));

    output = true;

end
