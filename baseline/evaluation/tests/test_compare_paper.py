import unittest
from evaluation.compare_paper import reference_cells, REFERENCE, compare


class PaperComparisonTest(unittest.TestCase):
    def test_exact_published_count_and_anomalies(self):
        ref = reference_cells(REFERENCE)
        self.assertEqual(len(ref),216)
        rows = compare(ref, [])
        self.assertEqual(len(rows),216)
        flagged = { (r['dataset'],r['query'],r['process'],r['graph'])
                    for r in rows if r['published_triplet_nonmonotone'] }
        self.assertEqual(flagged,{('coco','L','fq','wikidata'),('coco','S_links','fc','dbpedia')})
        self.assertTrue(all(r['updated'] is None for r in rows))

    def test_delta_and_partial_coverage(self):
        ref=reference_cells(REFERENCE)
        row={
            'dataset':'coco','condition':'S|fq','graph':'wikidata',
            'parent_selection':'instance_first_min_english_label','status':'complete',
            'n':80,'completed':80,'failed':0,'pending':0,'missing_ground_truth':0,
            'dataset_sha256':'test','run':'test','endpoint':'test','snapshot_version':'live',
            'hit_at_1':.1,'hit_at_3':.2,'hit_at_5':.3,
            'observed_hits_1':8,'observed_hits_3':16,'observed_hits_5':24,
        }
        records=compare(ref,[row])
        first=records[0]
        self.assertEqual((first['published'],first['updated'],first['delta_percentage_points']),('0.08',.1,'2.00'))
        self.assertEqual(sum(r['updated'] is not None for r in records),3)
        row['parent_selection']='historical'
        with self.assertRaises(ValueError):
            compare(ref,[row])
