function output= Construct_Velocities_(Model)

    F= Model.Constraints;
    q= Model.q;
    qdot= Model.qdot;
    qdotdot= Model.qdotdot;
    driver=Model.Drivers;
    Constraints=[F; driver];
    
    J= jacobian(Constraints, q);
    Jdot= jacobian(J*qdot, q);
    
    neq = length(Constraints);
    ngdl = length(driver);
    
    syms t
    Derivatives=-diff(Constraints,t);
    Derivatives2=-diff(Derivatives,t);
    
    for i=1:neq
        tdot{i,1}= sprintf('     tdot(%.0f,:)= %s;', i, Derivatives(i));
        tdotdot{i,1}= sprintf('     tdotdot(%.0f,:)= %s;', i, Derivatives2(i));
    end
    
%% Construct velocities function
    filename=Model.filename;
    fprintf(filename, 'function V = Velocities_%s(Model, t, S)\n\n', Model.Name);

% Parametros del Modelo    
    fprintf(filename, '%s \n', '%% Model parameters');
    fprintf(filename, '      Param= Parameters_%s(0,S(:,1));\n',Model.Name);
    s1=symvar([q; 't']);
    s2=symvar(Derivatives);
    for i=1:length(s2)
        if ~ismember(s2(i),s1) 
            fprintf(filename, '      %s= Param.%s;\n',s2(i),s2(i));
        end
    end
    fprintf(filename, '\n');
    
    fprintf(filename, '%s \n', '%% Jacobian matrix');
    fprintf(filename, '      JacobianMatrix = @Jacobian_%s;\n\n',Model.Name);


    fprintf(filename, '%s \n', '%% Time derivative of constraints');
    fprintf(filename, '%s \n', '      tdot=zeros(size(S));');

    for i=1:length(Constraints)
        fprintf(filename, ' %s \n', tdot{i,1});
    end

    fprintf(filename, '\n      for i=1:size(S,2)\n');
    fprintf(filename, '          V(:,i)=JacobianMatrix(S(:,i),t)\\tdot(:,i);\n');
    fprintf(filename, '      end\n');

    fprintf(filename, ' \n%s \n\n', 'end');
        
%% Construct accelerations function
    fprintf(filename, 'function Acel = Accelerations_%s(Model, t, S, V)\n\n', Model.Name);

% Parametros del Modelo    
    fprintf(filename, '%s \n', '%% Model parameters');
    fprintf(filename, '      Param= Parameters_%s(0,S(:,1));\n',Model.Name);
    s1=symvar([q; qdot; qdotdot; 't']);
    s2=symvar([Derivatives; Derivatives2]);
    for i=1:length(s2)
        if ~ismember(s2(i),s1) 
            fprintf(filename, '      %s= Param.%s;\n',s2(i),s2(i));
        end
    end
    fprintf(filename, '\n');
    
    fprintf(filename, '%s \n', '%% Jacobian matrix');
    fprintf(filename, '      JacobianMatrix = @Jacobian_%s;\n\n',Model.Name);
    fprintf(filename, '      JacobianMatrixQdot = @JacobianQdot_%s;\n\n',Model.Name);


    fprintf(filename, '%s \n', '%% Time derivative of constraints');
    fprintf(filename, '%s \n', '      tdot=zeros(size(S));');
    fprintf(filename, '%s \n', '      tdotdot=zeros(size(S));');

    for i=1:length(Constraints)
        fprintf(filename, ' %s \n', tdot{i,1});
    end
    for i=1:length(Constraints)
        fprintf(filename, ' %s \n', tdotdot{i,1});
    end

    fprintf(filename, '\n      for i=1:size(S,2)\n');
    fprintf(filename, '          Acel(:,i)=-JacobianMatrix(S(:,i),t)\\(JacobianMatrixQdot(S(:,i),V(:,i),t)*V(:,i)+tdotdot(:,i));\n');
    fprintf(filename, '      end\n');

    fprintf(filename, ' \n%s \n\n', 'end');
    
    output = true;
 
end
