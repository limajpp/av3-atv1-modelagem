from ortools.linear_solver import pywraplp

def resolver_problema_corte(tam_barra, padroes, tam_cortes, demandas):

    num_padroes = len(padroes)
    num_itens = len(tam_cortes)
    #limite_superior = sum(demandas)

    # Calcula desperdícios dos padrões
    desperdicios = []
    for padrao in padroes:
        total_usado = sum(padrao[i] * tam_cortes[i] for i in range(num_itens))
        desperdicio = tam_barra - total_usado
        desperdicios.append(desperdicio)

    # Melhor solução encontrada
    melhor_solucao = None
    melhor_valor = float('inf')

    # Fila de nós a explorar: cada elemento é uma lista de restrições adicionais
    # Cada restrição adicional é uma tupla: (indice_variavel, tipo, valor)
    # tipo: 'floor' para <= ou 'ceil' para >=
    fila = []  # Usa lista simples como pilha
    fila.append([])  # Começa com nó raiz (sem restrições adicionais)
    
    nos_explorados = 0


    while fila:
        # Pega o próximo nó da fila 
        restricoes_adicionais = fila.pop() 
        
        nos_explorados += 1
        solver = pywraplp.Solver.CreateSolver('GLOP')
        infinity = solver.infinity()
        if not solver:
            continue
        
        #criar os padrões como variáveis.
        variaveis = []
        for j in range(num_padroes):
            variaveis.append(solver.NumVar(0, infinity, f'x{j+1}'))
        
        # Função objetivo
        objetivo = solver.Objective()
        for j in range(num_padroes):
            objetivo.SetCoefficient(variaveis[j], desperdicios[j])
        objetivo.SetMinimization()
        
        # Restrições básicas de demanda
        for i in range(num_itens):
            restricao = solver.Constraint(demandas[i], solver.infinity())
            for j in range(num_padroes):
                restricao.SetCoefficient(variaveis[j], padroes[j][i])
        
        # Adiciona restrições adicionais do Branch and Bound
        for (indice_var, tipo, valor) in restricoes_adicionais:
            if tipo == 'floor':
                # x_j <= valor
                restricao = solver.Constraint(-solver.infinity(), valor)
                restricao.SetCoefficient(variaveis[indice_var], 1)
            elif tipo == 'ceil':
                # x_j >= valor
                restricao = solver.Constraint(valor, solver.infinity())
                restricao.SetCoefficient(variaveis[indice_var], 1)
        
        # Resolve o problema relaxado
        status = solver.Solve()


        # Poda por inviabilidade
        #Onde deve ser implementado o log
        # quando tem restrições que inviabilizam a solução.
        if status != pywraplp.Solver.OPTIMAL:
            continue
        
        valor_objetivo = objetivo.Value()
        print(f"esse é o valor objetivo: {valor_objetivo}")
        
        # Poda por limitante
        # se o valor encontrado é maior que o melhor valor, então é poda por qualidade.
        #Onde deve ser implementado o log
        if valor_objetivo >= melhor_valor:
            continue
        
        # Verifica se a solução é inteira
        #não ramifica se a soluçao foi inteira!
        solucao = [variaveis[j].solution_value() for j in range(num_padroes)]
        eh_inteira = True
        indice_fracionario = -1
        max_fracao = 0
        
        for j in range(num_padroes):
            valor = solucao[j]
            fracao = valor - int(valor) 
            
            if fracao > 1e-6:  # Tolerância para considerar não-inteiro
                eh_inteira = False
                # Seleciona a variável com maior parte fracionária
                if fracao > max_fracao:
                    max_fracao = fracao
                    indice_fracionario = j
        
        if eh_inteira:
            # Encontrou solução inteira
            if valor_objetivo < melhor_valor:
                melhor_valor = valor_objetivo
                melhor_solucao = solucao.copy() #salva os valores das variáveis da melhor solução.
                print(f"Nova melhor solução encontrada! Valor: {melhor_valor:.2f}")
        else:
            #pega o valor escolhido para ser o "fracionado"
            valor_fracionario = solucao[indice_fracionario]
            
            # Função floor: retorna a parte inteira inferior
            floor_valor = int(valor_fracionario)
            # Função ceil: retorna a parte inteira superior
            ceil_valor = floor_valor + 1 if valor_fracionario > floor_valor else floor_valor
            
            #vai passar os valores para os ramos.
            # Nó filho 1: x_j <= floor(valor_fracionario)
            novas_restricoes_floor = restricoes_adicionais.copy()
            novas_restricoes_floor.append((indice_fracionario, 'floor', floor_valor))
            fila.append(novas_restricoes_floor)
            
            # Nó filho 2: x_j >= ceil(valor_fracionario)
            novas_restricoes_ceil = restricoes_adicionais.copy()
            novas_restricoes_ceil.append((indice_fracionario, 'ceil', ceil_valor))
            fila.append(novas_restricoes_ceil)
    
    print(f"\nBranch and Bound concluído!")
    print(f"Nós explorados: {nos_explorados}")
    
    if melhor_solucao:
        print(f"\nSolução ótima:")
        print(f"Valor objetivo (desperdício): {melhor_valor:.2f}")
        print(f"\nQuantidade de barras por padrão:")
        for j in range(num_padroes):
            if melhor_solucao[j] > 0.5:
                print(f"  Padrão {j+1} {padroes[j]}: {int(round(melhor_solucao[j]))} barras")
        print(f"\nTotal de barras utilizadas: {int(round(sum(melhor_solucao)))}")
    else:
        print("Nenhuma solução viável encontrada.")
    


    resultado = {
        'status': status,
        'padroes': padroes,
        'desperdicios': desperdicios,
        'variaveis': variaveis,
        'solver': solver,
        'num_itens': num_itens,
        'demandas': demandas,
        'tam_cortes': tam_cortes,
        'tam_barra': tam_barra,
        'desperdicio_minimo': melhor_valor
    }

    return resultado

def exibir_modelo(resultado):
    padroes = resultado['padroes']
    desperdicios = resultado['desperdicios']
    variaveis = resultado['variaveis']
    num_itens = resultado['num_itens']
    demandas = resultado['demandas']
    tam_cortes = resultado['tam_cortes']

    print("\n--- MODELO DE PROGRAMACAO LINEAR ---\n")

    print("Minimizar:")
    termos_fo = []
    for j in range(len(padroes)):
        desperdicio_unitario = desperdicios[j]
        if desperdicio_unitario > 0:
            termos_fo.append(f"{desperdicio_unitario}x{j+1}")
        else:
            termos_fo.append(f"0x{j+1}")
    print("  " + " + ".join(termos_fo))

    print("\nSujeito a:")
    for i in range(num_itens):
        termos = []
        for j in range(len(padroes)):
            coef = padroes[j][i]
            if coef > 0:
                termos.append(f"{coef}x{j+1}")
        if termos:
            print(f"  {' + '.join(termos)} >= {demandas[i]}")

    print(f"\n  x1, ..., x{len(padroes)} >= 0 e inteiras")

    print("\n--- TIPO DO PROBLEMA ---")
    print("PLI (Programacao Linear Inteira)")

def exibir_solucao(resultado):
    status = resultado['status']
    solver = resultado['solver']
    variaveis = resultado['variaveis']
    padroes = resultado['padroes']
    desperdicios = resultado['desperdicios']
    tam_barra = resultado['tam_barra']
    tam_cortes = resultado['tam_cortes']
    desperdicio_minimo = resultado.get('desperdicio_minimo')

    if status == pywraplp.Solver.OPTIMAL:
        print("\n--- SOLUCAO OTIMA ENCONTRADA ---\n")

        print("Padroes utilizados:")
        total_barras = 0
        total_desperdicio = 0

        for j in range(len(variaveis)):
            valor = int(variaveis[j].solution_value())
            if valor > 0:
                padrao = padroes[j]
                desperdicio_unitario = desperdicios[j]

                print(f"  Padrao {j+1}: {padrao}")
                print(f"    Quantidade: {valor} barras")
                print(f"    Desperdicio por barra: {desperdicio_unitario}m")
                print(f"    Desperdicio total: {valor * desperdicio_unitario}m")

                composicao = []
                for i in range(len(padrao)):
                    if padrao[i] > 0:
                        composicao.append(f"{padrao[i]}x{tam_cortes[i]}m")
                print(f"    Composicao: {' + '.join(composicao)}")
                print()

                total_barras += valor
                total_desperdicio += valor * desperdicio_unitario

        print(f"Total de barras utilizadas: {total_barras}")
        print(f"Desperdicio total: {total_desperdicio}m")
        if desperdicio_minimo is not None:
            print(f"Desperdicio minimo garantido pelo modelo: {desperdicio_minimo}m")
            print(f"Total de barras minimizado sob esse desperdicio: {solver.Objective().Value()}")
        else:
            print(f"Valor da funcao objetivo (desperdicio total): {total_desperdicio}")

    elif status == pywraplp.Solver.FEASIBLE:
        print("\nSolucao viavel encontrada (nao otima).")
    else:
        print("\nNenhuma solucao encontrada.")
