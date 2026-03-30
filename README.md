aller dans :
File---> Run Script---->submarine_abaqus_v6.py
puis :
File----> Run Script---->fix_convergence_v5.py
puis dans la console de Abaqus copier coller cela:
mdb.jobs['Sub_1000m_v5'].submit()
mdb.jobs['Sub_1000m_v5'].waitForCompletion()
