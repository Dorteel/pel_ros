"""The lexical operations used by Algorithms 1 and 2."""


class WordNet:
    def __init__(self):
        import nltk
        from nltk.corpus import wordnet31

        self.corpus = wordnet31
        self.edit_distance = nltk.edit_distance

    def synsets(self, label: str):
        # The four lookup forms are taken from the recovered author code.
        variations = (
            label,
            label.replace(" ", "_"),
            label.replace(" ", ""),
            label.split(" ")[-1],
        )
        for variant in dict.fromkeys(variations):
            synsets = self.corpus.synsets(variant, pos=self.corpus.NOUN)
            if synsets:
                return synsets
        return []

    def names(self, label: str) -> list[str]:
        names = [label]
        for synset in self.synsets(label):
            for lemma in synset.lemmas():
                name = lemma.name()
                names.append(name)
                names.append(name.replace("_", " "))
        return list(dict.fromkeys(names))

    def distance(self, first: str, second: str) -> int:
        return self.edit_distance(first, second)
